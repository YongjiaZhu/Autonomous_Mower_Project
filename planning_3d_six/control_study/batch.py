#!/usr/bin/env python3
"""Frozen A* routes from benchmark.CASES -> 4 controllers, same Gazebo reset.

Default 8 cases x 4 control algorithms; dry-run works without ROS/Gazebo.
When reset fails, abort batch, not silently compare different starts.
"""
import argparse
import csv
import io
import json
import hashlib
import math
from datetime import datetime
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import traceback
import os

HERE=Path(__file__).resolve().parent
PKG=HERE.parent
WS=PKG.parent
sys.path.insert(0,str(PKG/'src'))
from benchmark import CASES
from world import read_world
from planners import plan_one
from controllers import NAMES
from path_tools import frozen_astar_route, clearance_aware_astar
from record_gazebo import GazeboRecorder, get_gazebo_window, concatenate_videos

COLS=['case','controller','status','reason','start_x','start_y','start_yaw_rad','goal_x','goal_y',
      'path_sha256','planned_length_m','planning_ms','elapsed_wall_s','elapsed_sim_s',
      'measured_distance_m','mean_cross_track_error_m','rmse_cross_track_m',
      'max_cross_track_error_m','rmse_heading_error_rad','mean_measured_speed_mps',
      'mean_angular_accel_abs_rps2','mean_control_compute_ms','max_control_compute_ms',
      'final_goal_distance_m','samples','run_dir','log_file']


def parse():
    ap=argparse.ArgumentParser(description='A* fixed-route tracking study: PID, PurePursuit, LQR, MPC')
    ap.add_argument('--world',default='src/mower_gazebo/worlds/lawn_garden.sdf')
    ap.add_argument('--case',action='append',help='Exact C01-C08 case; repeat to select many')
    ap.add_argument('--cases',type=int,default=8,help='First N cases; default 8')
    ap.add_argument('--controller',action='append',choices=NAMES,help='Subset controllers; repeat')
    ap.add_argument('--speed',type=float,default=.35)
    ap.add_argument('--scan-stop-m',type=float,default=.10)
    ap.add_argument('--radius',type=float,default=.35)
    ap.add_argument('--margin',type=float,default=.10)
    ap.add_argument('--resolution',type=float,default=.20)
    ap.add_argument('--heading-mode',choices=['path','goal','east'],default='path',
                    help='Default path: same first A* segment yaw for all controllers')
    ap.add_argument('--max-seconds',type=float,default=None)
    ap.add_argument('--dry-run',action='store_true')
    ap.add_argument('--raw-astar',action='store_true',help='Use original distance-only A*, without smoothing')
    ap.add_argument('--pid-kp-lat',type=float,default=3.0)
    ap.add_argument('--pid-kp-yaw',type=float,default=1.10)
    ap.add_argument('--pid-ki-lat',type=float,default=.045)
    ap.add_argument('--pid-kd-lat',type=float,default=.10)
    ap.add_argument('--clearance-weight',type=float,default=2.0,help='A* clearance penalty strength (default 2.0)')
    ap.add_argument('--target-clearance',type=float,default=.90,help='Desired clearance to raw obstacle (m), default 0.90')
    ap.add_argument('--record-case',default='C05_diagonal',
                    help='Record actual Gazebo GUI for all controllers in this case; default C05_diagonal')
    ap.add_argument('--no-video',action='store_true',
                    help='Disable Gazebo window recording (for unbiased performance benchmarks)')
    ap.add_argument('--video-fps',type=int,default=12)
    ap.add_argument('--video-window-pattern',default='Gazebo|Ignition',
                    help='Regex to find the Gazebo X11 window')
    ap.add_argument('--video-window-id',default=None,
                    help='Override Gazebo X11 window id, e.g. 0x3800003')
    ap.add_argument('--out',help='Optional output directory')
    ap.add_argument('--resume',help='Resume an interrupted experiment in its existing output folder; preserves verified completed trials')
    ap.add_argument('--reset-attempts',type=int,default=3,help='Gazebo set_pose attempts (default: 3)')
    ap.add_argument('--reset-timeout-ms',type=int,default=20000,help='Gazebo set_pose timeout per attempt in milliseconds (default: 20000)')
    a=ap.parse_args()
    if not 1<=a.cases<=8:ap.error('--cases 1..8')
    if a.resume and a.out:ap.error('Use either --resume or --out, not both')
    if not 1<=a.reset_attempts<=10:ap.error('--reset-attempts must be 1..10')
    if not 1000<=a.reset_timeout_ms<=120000:ap.error('--reset-timeout-ms must be 1000..120000')
    if not 0<a.speed<=2.2:ap.error('--speed in (0,2.2]')
    if not 0<=a.scan_stop_m<=5:ap.error('--scan-stop-m in [0,5]')
    if not 1<=a.video_fps<=30:ap.error('--video-fps in [1,30]')
    if a.clearance_weight<0 or a.target_clearance<=0:ap.error('invalid A* clearance parameters')
    if not 0<=a.pid_kp_lat<=10 or not 0<=a.pid_kp_yaw<=10 or not 0<=a.pid_ki_lat<=5 or not 0<=a.pid_kd_lat<=5:
        ap.error('PID gains must be nonnegative and in reasonable bounds')
    return a


def run_cli(cmd, timeout=15):
    return subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,
                          timeout=timeout,check=False)


def check_gazebo():
    if not shutil.which('ros2') or not shutil.which('gz'):
        raise RuntimeError('Missing ros2/gz CLI. Source /opt/ros/humble/setup.bash and install/setup.bash')
    nodes=run_cli(['ros2','node','list'],timeout=14)
    if nodes.returncode!=0 or '/mower_bridge' not in nodes.stdout.splitlines():
        raise RuntimeError('Bridge /mower_bridge missing. Start Gazebo with start_gazebo_planning_only.sh first')
    nodes_set=set(nodes.stdout.splitlines())
    banned={'/gazebo_six_planner_follower','/astar_controller_study','/controller_server',
            '/bt_navigator','/mower_manual_mapping_panel','/mower_manual_mapping_panel_v2',
            '/mower_frontier_explorer'}
    if nodes_set & banned:raise RuntimeError('Close other control nodes: '+str(sorted(nodes_set & banned)))
    services=run_cli(['gz','service','-l'],timeout=15)
    if services.returncode or '/world/lawn_garden/set_pose' not in services.stdout.splitlines():
        raise RuntimeError('Gazebo set_pose missing: Gazebo server may be stopped or world name mismatched')


def reset_robot(s, yaw, attempts=3, timeout_ms=20000):
    """Retry transient Gazebo service timeouts without skipping verified reset.

    Never launch a follower unless set_pose explicitly returns data:true.
    """
    req=(f'name: "mower_415x" position {{ x: {s[0]:.8f} y: {s[1]:.8f} z: 0.012 }} '
         f'orientation {{ z: {math.sin(yaw/2):.10f} w: {math.cos(yaw/2):.10f} }}')
    cmd=['gz','service','-s','/world/lawn_garden/set_pose','--reqtype','gz.msgs.Pose',
         '--reptype','gz.msgs.Boolean','--timeout',str(timeout_ms),'--req',req]
    errors=[]
    for i in range(1, attempts+1):
        try:
            p=run_cli(cmd,timeout=timeout_ms/1000.0+12)
            if p.returncode==0 and re.search(r'\bdata:\s*true\b',p.stdout,re.I):
                print(f'[RESET OK] Gazebo acknowledged set_pose on attempt {i}/{attempts}',flush=True)
                time.sleep(2.5)
                return
            detail=f'rc={p.returncode} output={p.stdout[-380:].strip()}'
        except subprocess.TimeoutExpired as exc:
            detail=f'CLI subprocess timeout after {timeout_ms/1000.0+12:.1f}s'
        errors.append(detail)
        print(f'[RESET RETRY] {i}/{attempts}: {detail}',flush=True)
        if i<attempts:time.sleep(min(3*i,8))
    raise RuntimeError('Gazebo set_pose never acknowledged after '
        f'{attempts} attempts; controller NOT launched. '
        'Check Gazebo server, /clock and /world/lawn_garden/set_pose. '
        ' | '.join(errors)[-950:])


def csv_save(path,rows):
    with path.open('w',newline='',encoding='utf8') as f:
        w=csv.DictWriter(f,fieldnames=COLS,extrasaction='ignore');w.writeheader();w.writerows(rows)


def main():
    a=parse()
    os.chdir(WS)
    from controllers import tangent
    world=Path(a.world).resolve()
    if not world.exists():raise SystemExit('SDF file not found: '+str(world))
    active_cases=a.case or list(CASES)[:a.cases]
    active_cases=list(dict.fromkeys(active_cases))
    if set(active_cases)-set(CASES):
        raise SystemExit('Invalid cases: '+str(set(active_cases)-set(CASES))+'; available '+', '.join(CASES))
    controllers=list(dict.fromkeys(a.controller or NAMES))
    if a.record_case not in CASES:
        raise SystemExit('Unknown --record-case: '+a.record_case+'; available '+', '.join(CASES))
    record_enabled=not a.no_video and not a.dry_run and a.record_case in active_cases
    root=(Path(a.resume).expanduser().resolve() if a.resume else
          Path(a.out).resolve() if a.out else
          PKG/f'astar_control_study_{datetime.now():%Y%m%d_%H%M%S}')
    if a.resume and not (root/'config.json').is_file():
        raise RuntimeError('Resume directory must contain the original config.json: '+str(root))
    root.mkdir(parents=True,exist_ok=True)
    (root/'figures').mkdir(exist_ok=True)
    (root/'runs').mkdir(exist_ok=True)
    (root/'logs').mkdir(exist_ok=True)
    grid=read_world(str(world),resolution=a.resolution,footprint_radius=a.radius,extra_margin=a.margin)
    import numpy as np
    np.savez_compressed(root/'world_grid.npz',blocked=grid.blocked,raw_blocked=grid.raw_blocked,
                        origin=grid.origin,resolution=grid.resolution)
    cases={}
    for case in active_cases:
        s0,t0=CASES[case]
        s=grid.snap(s0);t=grid.snap(t0)
        if a.raw_astar:
            plan=plan_one('A*',grid,s,t,seed=0)
            if not plan['success'] or not grid.path_ok(plan['path']):
                raise RuntimeError('Distance-only A* planning failed: '+case)
            pts=frozen_astar_route(grid,plan['path'],shortcut=False)
        else:
            started=time.perf_counter()
            route,expanded=clearance_aware_astar(grid,s,t,
                target_clearance=a.target_clearance,weight=a.clearance_weight)
            if not route or not grid.path_ok(route):
                raise RuntimeError('Clearance-aware A* failed: '+case)
            pts=frozen_astar_route(grid,route,shortcut=True)
            plan=dict(success=True,planning_ms=(time.perf_counter()-started)*1000,
                      expanded=expanded)
        plan['path']=pts
        plan['length_m']=sum(math.dist(p,q) for p,q in zip(pts,pts[1:]))
        if a.heading_mode=='goal':yaw=math.atan2(t[1]-s[1],t[0]-s[0])
        elif a.heading_mode=='east':yaw=0.
        else:yaw=tangent(pts,0.)
        freeze=root/'runs'/case/'astar_reference.csv'
        freeze.parent.mkdir(parents=True,exist_ok=True)
        buf=io.StringIO(newline='')
        writer=csv.writer(buf);writer.writerow(['x','y']);writer.writerows(pts)
        frozen_contents=buf.getvalue()
        if a.resume and freeze.exists() and freeze.read_bytes()!=frozen_contents.encode('utf8'):
            raise RuntimeError('A* path changed since previous run; refusing to mix experiments: '+case)
        freeze.write_text(frozen_contents,encoding='utf8',newline='')
        cases[case]=dict(start=s,goal=t,yaw=yaw,plan=plan,route=str(freeze))
        print(f'[A*] {case}: start={s}, goal={t}, distance={plan["length_m"]:.2f}m, '
              f'planned_once={freeze}',flush=True)
    config=dict(world=str(world),controllers=controllers,
                cases={key:dict(start=c['start'],goal=c['goal'],yaw=c['yaw'],reference=c['route'],
                                planned_length_m=c['plan']['length_m']) for key,c in cases.items()},
                speed_limit=a.speed,scan_stop_m=a.scan_stop_m,radius=a.radius,
                margin=a.margin,resolution=a.resolution,heading_mode=a.heading_mode,
                route_preparation=('deduplicated_raw_Astar' if a.raw_astar else 'clearance_cost_Astar_plus_safe_shortcuts'),
                target_clearance_m=a.target_clearance,clearance_weight=a.clearance_weight,
                pid_gains=dict(kp_lat=a.pid_kp_lat,kp_yaw=a.pid_kp_yaw,ki_lat=a.pid_ki_lat,kd_lat=a.pid_kd_lat),
                lqr_weights=dict(Q_lateral=20.0,Q_heading=2.0,R_omega=.8),
                run_mode='dry_run' if a.dry_run else 'gazebo',
                recording=dict(enabled=record_enabled,record_case=a.record_case,
                               fps=a.video_fps,window_id=a.video_window_id,
                               video_note='Real Gazebo GUI recording uses ffmpeg X11 window capture; no audio.'),
                note='Frozen A* route per case, same reset pose for 4 controllers, /odom only; collisions NOT independently measured.')
    preserved_rows=[]
    if a.resume:
        previous=json.loads((root/'config.json').read_text(encoding='utf8'))
        # Only flags unrelated to controller physics (video/reset timing) may differ.
        equal_keys=['world','controllers','speed_limit','scan_stop_m','radius','margin',
                    'resolution','heading_mode','route_preparation','target_clearance_m',
                    'clearance_weight','pid_gains','lqr_weights']
        for key in equal_keys:
            if previous.get(key)!=config.get(key):
                raise RuntimeError(f'--resume setup mismatch in {key}. '
                                   'Use the original physical parameters, or start a fresh run.')
        if set(previous.get('cases',{}))!=set(cases):
            raise RuntimeError('--resume case selection differs from original 8-case experiment')
        if (root/'all_trials.csv').exists():
            with (root/'all_trials.csv').open(newline='',encoding='utf8') as f:
                for record in csv.DictReader(f):
                    if record.get('status')!='completed':continue
                    key=(record.get('case'),record.get('controller'))
                    if key[0] not in cases or key[1] not in controllers:continue
                    result_file=root/'runs'/key[0]/key[1]/'result.json'
                    if not result_file.exists():
                        print('[RESUME WARN] Missing result.json, will retry:',key,flush=True)
                        continue
                    result=json.loads(result_file.read_text(encoding='utf8'))
                    if result.get('status')!='completed':
                        print('[RESUME WARN] Inconsistent result.json, will retry:',key,flush=True)
                        continue
                    original_route=Path(cases[key[0]]['route']).read_bytes()
                    if result.get('path_sha256')!=hashlib.sha256(original_route).hexdigest():
                        raise RuntimeError('Resume path checksum mismatch: '+str(key))
                    preserved_rows.append(record)
        print(f'[RESUME] Preserving {len(preserved_rows)} verified completed trials; '
              'retrying uncompleted trials in original directory:',root,flush=True)
    else:
        (root/'config.json').write_text(json.dumps(config,indent=2,ensure_ascii=False),encoding='utf8')
    print('[INFO] Expected trials:',len(cases)*len(controllers),' | saved to',root,flush=True)
    from plot_study import report
    if a.dry_run:
        report(root,cases,[],controllers)
        print('DRY RUN finished: paths verified, no robot operated.',flush=True)
        return 0
    check_gazebo()
    videos=root/'videos';videos.mkdir(exist_ok=True)
    if record_enabled:
        # Fail before doing the first of 32 runs if video capture is unavailable.
        window=get_gazebo_window(a.video_window_pattern,a.video_window_id)
        print('[VIDEO] Gazebo X11 window:',window,flush=True)
        preflight=GazeboRecorder(videos/'_recording_preflight.mp4','C05','VIDEO_PREFLIGHT',
                                 frame_rate=a.video_fps,window_pattern=a.video_window_pattern,
                                 window_id=a.video_window_id)
        preflight.start(duration=2.)
        try:
            preflight.process.wait(timeout=15.)
        finally:
            preflight.stop()
        print('[VIDEO] Preflight recording OK:',preflight.output,flush=True)
        print('[VIDEO] Will record full Gazebo run for',a.record_case,
              'on each of',controllers,flush=True)
    rows=list(preserved_rows)
    preserved_keys={(r['case'],r['controller']) for r in preserved_rows}
    interrupted=False
    try:
        for case,c in cases.items():
            for controller in controllers:
                if (case,controller) in preserved_keys:
                    print(f'[RESUME SKIP] {case}/{controller}: previously completed and verified',flush=True)
                    continue
                print(f'\n[RESET] {case} | {controller} | X,Y={c["start"]} yaw={c["yaw"]:.3f}',flush=True)
                rec=dict(case=case,controller=controller,status='not_started',reason='not_started',
                         start_x=c['start'][0],start_y=c['start'][1],start_yaw_rad=c['yaw'],
                         goal_x=c['goal'][0],goal_y=c['goal'][1],
                         planned_length_m=c['plan']['length_m'],planning_ms=c['plan']['planning_ms'])
                run_dir=root/'runs'/case/controller
                rec['run_dir']=str(run_dir)
                log=root/'logs'/f'{case}_{controller}.log';rec['log_file']=str(log)
                # Capture the complete visual process INCLUDING model reset, then tracking.
                recorder=None
                if record_enabled and case==a.record_case:
                    dest=videos/f'{case}_{controller}.mp4'
                    recorder=GazeboRecorder(dest,case,controller,frame_rate=a.video_fps,
                            window_pattern=a.video_window_pattern,window_id=a.video_window_id).start()
                    print('[REC] Gazebo GUI recording started:',dest,flush=True)
                # IMPORTANT: require set_pose success before starting any follower.
                try:reset_robot(c['start'],c['yaw'],
                                attempts=a.reset_attempts,timeout_ms=a.reset_timeout_ms)
                except Exception as exc:
                    if recorder:
                        try:recorder.stop()
                        except Exception as video_exc:print('[VIDEO WARN]',video_exc,flush=True)
                    rec.update(status='reset_failed',reason=str(exc));rows.append(rec)
                    csv_save(root/'all_trials.csv',rows)
                    raise
                max_seconds=a.max_seconds or max(75.,min(480.,50.+3.2*c['plan']['length_m']/a.speed))
                cmd=[sys.executable,str(HERE/'follow_astar.py'),'--world',str(world),
                     '--path-file',c['route'],'--grid-file',str(root/'world_grid.npz'),
                     '--case',case,'--controller',controller,'--world-pose',str(c['start'][0]),
                     str(c['start'][1]),f"{c['yaw']:.9f}",'--speed',str(a.speed),
                     '--scan-stop-m',str(a.scan_stop_m),'--radius',str(a.radius),
                     '--pid-kp-lat',str(a.pid_kp_lat),'--pid-kp-yaw',str(a.pid_kp_yaw),
                     '--pid-ki-lat',str(a.pid_ki_lat),'--pid-kd-lat',str(a.pid_kd_lat),
                     '--margin',str(a.margin),'--resolution',str(a.resolution),
                     '--max-seconds',str(max_seconds),'--out',str(run_dir)]
                print(f'[RUN] {case} + A* + {controller} max={max_seconds:.0f}s; log={log}',flush=True)
                with log.open('w',encoding='utf8') as fp:
                    p=subprocess.Popen(cmd,stdout=fp,stderr=subprocess.STDOUT,start_new_session=True)
                    try:
                        while p.poll() is None:time.sleep(.25)
                    except KeyboardInterrupt:
                        p.send_signal(signal.SIGINT)
                        try:p.wait(timeout=9)
                        except subprocess.TimeoutExpired:
                            p.terminate()
                            try:p.wait(timeout=3)
                            except subprocess.TimeoutExpired:p.kill();p.wait()
                        if recorder:
                            try:recorder.stop()
                            except Exception as video_exc:print('[VIDEO WARN]',video_exc,flush=True)
                        raise
                video_error=None
                if recorder:
                    try:
                        saved=recorder.stop()
                        print('[REC SAVED]',saved,'size=',saved.stat().st_size,'bytes',flush=True)
                    except Exception as exc:
                        video_error=exc
                        print('[VIDEO ERROR]',exc,file=sys.stderr,flush=True)
                result_file=run_dir/'result.json'
                if result_file.exists():
                    stats=json.loads(result_file.read_text(encoding='utf8'))
                    rec.update({k:v for k,v in stats.items() if k in COLS})
                    rec['status']=stats['status'];rec['reason']=stats['reason']
                else:
                    rec.update(status='execution_failed',reason=f'no_result_json_process_exit_{p.returncode}')
                rows.append(rec)
                csv_save(root/'all_trials.csv',rows)
                print(f'[RESULT] {case}/{controller}: {rec["status"]} ({rec["reason"]})',flush=True)
                if rec['status']!='completed':
                    print('[LOG TAIL] '+' | '.join(log.read_text(encoding='utf8',errors='replace').splitlines()[-3:])[-800:],flush=True)
                if video_error is not None:
                    raise RuntimeError('Actual Gazebo recording failed for '+case+'/'+controller+': '+str(video_error))
                time.sleep(.5)
    except KeyboardInterrupt:
        interrupted=True;print('\n[STOP] Operator interruption, collecting partial results...',flush=True)
    except Exception as exc:
        interrupted=True;print('[ABORT]',exc,file=sys.stderr,flush=True)
        traceback.print_exc(limit=3)
    finally:
        if record_enabled:
            clips=[videos/f'{a.record_case}_{name}.mp4' for name in controllers]
            clips=[c for c in clips if c.exists() and c.stat().st_size>8192]
            if clips:
                print('[VIDEO] Individual recordings:',*[str(c) for c in clips],sep='\n  ',flush=True)
                if len(clips)==len(controllers):
                    try:
                        merged=concatenate_videos(clips,videos/f'{a.record_case}_all_controllers.mp4')
                        if merged:print('[VIDEO] Combined video:',merged,flush=True)
                    except Exception as exc:print('[VIDEO WARN] Join failed:',exc,flush=True)
            else:print('[VIDEO WARN] No C05 recordings completed.',flush=True)
        csv_save(root/'all_trials.csv',rows)
        try:report(root,cases,rows,controllers)
        except Exception as exc:print('[PLOT ERROR]',exc,file=sys.stderr)
        counts={s:sum(r['status']==s for r in rows) for s in set(r['status'] for r in rows)}
        n=len(cases)*len(controllers)
        (root/'REPORT.txt').write_text(
            f'A* + controllers experiment; completed {sum(r["status"]=="completed" for r in rows)}/{n}; '
            f'attempted={len(rows)}/{n}; status_counts={counts}\n'
            '0.1m laser threshold may be below sensor range; /odom not independent ground truth.\n',encoding='utf8')
        print(f'\nSUMMARY attempts={len(rows)}/{n} completed={sum(r["status"]=="completed" for r in rows)}',flush=True)
        print('CSV:',root/'all_trials.csv',flush=True)
        print('FIGURES:',root/'figures',flush=True)
    return 2 if interrupted or len(rows)!=len(cases)*len(controllers) else 0


if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,RuntimeError) as exc:
        print('ERROR:',exc,file=sys.stderr);sys.exit(2)
