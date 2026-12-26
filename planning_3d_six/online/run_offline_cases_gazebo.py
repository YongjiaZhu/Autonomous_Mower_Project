#!/usr/bin/env python3
"""Run the exact offline benchmark C01-C08 cases in Gazebo (one robot, sequential methods).

Reuses benchmark.CASES and benchmark Grid.snap. Same static map, planning
parameters and random seed as offline counterpart. Visualizations compare
planned path with /odom-derived tracked path, not Gazebo ground-truth pose.
"""
import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import traceback

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
WORKSPACE = PKG.parent
sys.path.insert(0, str(PKG / 'src'))
from benchmark import CASES
from world import read_world
from planners import METHODS, plan_one

WORLD_DEFAULT = 'src/mower_gazebo/worlds/lawn_garden.sdf'
COLS = ['case','method','seed','start_x','start_y','start_yaw_rad','goal_x','goal_y',
        'status','reason','planning_ms','planned_length_m','elapsed_wall_s',
        'measured_distance_m','mean_cross_track_error_m','max_cross_track_error_m',
        'mean_measured_speed_mps','run_dir','log_file']


def parse():
    ap=argparse.ArgumentParser(description='Gazebo multi-case benchmark: original offline C01-C08 × six algorithms')
    ap.add_argument('--world',default=WORLD_DEFAULT)
    ap.add_argument('--case-file',help='Optional JSON cases, same format as offline benchmark --case-file')
    ap.add_argument('--cases',type=int,default=8,help='First N offline cases; default 8')
    ap.add_argument('--case',action='append',help='Only this case; repeat for several cases')
    ap.add_argument('--method',choices=METHODS,action='append',help='Run only named method; may repeat')
    ap.add_argument('--seed',type=int,default=0,help='Same random seed per algorithm/case; default 0')
    ap.add_argument('--speed',type=float,default=0.35)
    ap.add_argument('--scan-stop-m',type=float,default=0.10)
    ap.add_argument('--radius',type=float,default=0.35)
    ap.add_argument('--margin',type=float,default=0.10)
    ap.add_argument('--resolution',type=float,default=0.20)
    ap.add_argument('--rrt-iterations',type=int,default=2400)
    ap.add_argument('--prm-samples',type=int,default=450)
    ap.add_argument('--max-seconds',type=float,default=None,
                    help='Per-case override; default auto-scaled with expected path travel time')
    ap.add_argument('--heading-mode',choices=['goal','east'],default='goal',
                    help='Default goal: initial robot yaw points toward goal (matches Hybrid A* initial heading)')
    ap.add_argument('--dry-run',action='store_true',help='Run map/case checks + preview only, no ROS/Gazebo')
    ap.add_argument('--out',help='Optional output directory')
    a=ap.parse_args()
    if not (1<=a.cases<=100):ap.error('--cases must be >=1 and <=100')
    if not (0<a.speed<=2.2):ap.error('--speed must be 0..2.2 m/s')
    if not (0<=a.scan_stop_m<=5):ap.error('--scan-stop-m must be 0..5m')
    if not (0<a.radius<=1.0 and 0<=a.margin<=1.0):ap.error('invalid footprint radius or margin')
    if not (0.05<=a.resolution<=0.5):ap.error('invalid resolution')
    if a.rrt_iterations<1 or a.prm_samples<1 or a.seed<0:ap.error('invalid planner budget or seed')
    if a.max_seconds is not None and a.max_seconds<=0:ap.error('--max-seconds must be positive')
    return a


def run_command(args, timeout=None):
    return subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                          text=True,timeout=timeout,check=False)


def safety_check():
    if not shutil_which('ros2') or not shutil_which('gz'):
        raise RuntimeError('ROS2 or gz CLI unavailable: first source ROS2 and workspace setup')
    nodes=run_command(['ros2','node','list'],timeout=12)
    names=set(nodes.stdout.splitlines())
    conflicting={'/gazebo_six_planner_follower','/controller_server','/bt_navigator',
                 '/mower_manual_mapping_panel','/mower_manual_mapping_panel_v2','/mower_frontier_explorer'}
    hit=sorted(names & conflicting)
    if hit:raise RuntimeError('Another /cmd_vel controller exists: '+', '.join(hit))
    if '/mower_bridge' not in names:raise RuntimeError('No /mower_bridge; start Gazebo scene + bridge first')
    res=run_command(['gz','service','-l'],timeout=15)
    if res.returncode!=0 or '/world/lawn_garden/set_pose' not in res.stdout.splitlines():
        raise RuntimeError('Gazebo /world/lawn_garden/set_pose missing; cannot reset equal starts')


def shutil_which(s):
    from shutil import which
    return which(s)


def reset(start_x,start_y,yaw):
    req=(f'name: "mower_415x" position {{ x: {start_x:.8f} y: {start_y:.8f} z: 0.012 }} '
         f'orientation {{ z: {math.sin(yaw/2):.10f} w: {math.cos(yaw/2):.10f} }}')
    args=['gz','service','-s','/world/lawn_garden/set_pose',
          '--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean',
          '--timeout','6000','--req',req]
    res=run_command(args,timeout=14)
    if res.returncode!=0 or not re.search(r'\bdata:\s*true\b',res.stdout,re.I):
        raise RuntimeError('Gazebo set_pose failed: '+res.stdout.strip()[:800])
    time.sleep(3)


def safe_name(method):
    return ''.join(c for c in method if c.isalnum())


def report_csv(root,records):
    root.mkdir(parents=True,exist_ok=True)
    with (root/'all_trials.csv').open('w',newline='',encoding='utf8') as f:
        w=csv.DictWriter(f,fieldnames=COLS,extrasaction='ignore')
        w.writeheader();w.writerows(records)


def generate_visualizations(root, cases, methods, records, grid, preview=False):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    import numpy as np
    dest=root/'figures';dest.mkdir(parents=True,exist_ok=True)
    image=np.where(grid.raw_blocked,2,np.where(grid.blocked,1,0))
    bounds=(grid.origin[0],grid.origin[0]+grid.w*grid.resolution,
            grid.origin[1],grid.origin[1]+grid.h*grid.resolution)
    cmap=ListedColormap(['#e8f3e2','#b7b7b7','#303030'])
    palette={'Dijkstra':'#1f77b4','A*':'#ff7f0e','Theta*':'#2ca02c',
             'Hybrid A*':'#d62728','RRT*':'#9467bd','PRM':'#17becf'}
    by={(r['case'],r['method']):r for r in records}
    def base(ax):
        ax.imshow(image,origin='lower',extent=bounds,cmap=cmap,vmin=0,vmax=2,interpolation='nearest')
        ax.set(xlabel='Gazebo World X (m)',ylabel='Gazebo World Y (m)')
        ax.set_aspect('equal')
        ax.grid(alpha=.12)
    def csv_points(path,xx,yy):
        if not path.is_file():return []
        with path.open(newline='',encoding='utf8') as f:
            return [(float(p[xx]),float(p[yy])) for p in csv.DictReader(f)]
    for name,c in cases.items():
        s,t,yaw=c['start'],c['goal'],c['yaw']
        fig,ax=plt.subplots(figsize=(12,9))
        base(ax)
        for method in methods:
            r=by.get((name,method))
            if not r:continue
            folder=Path(r['run_dir']) if r.get('run_dir') else Path('__not_exists__')
            if not folder.is_absolute():folder=WORKSPACE/folder
            plan=csv_points(folder/'planned_world.csv','x','y')
            actual=csv_points(folder/'trajectory.csv','world_x','world_y')
            color=palette.get(method,'black')
            if plan:
                ax.plot(*zip(*plan),color=color,ls='--',lw=1.7,alpha=.9,
                        label=f'{method}: plan ({r["status"]})')
            else:ax.plot([],[],color=color,ls='--',label=f'{method}: {r["status"]}')
            if actual:
                ax.plot(*zip(*actual),color=color,lw=2.2,alpha=.92)
        ax.scatter(*s,s=100,c='lime',edgecolors='black',zorder=10,label='Start')
        ax.scatter(*t,s=200,c='red',marker='*',edgecolors='black',zorder=10,label='Goal')
        ax.set_title(f'{name}: offline C01-C08 coordinates | dashed = plan, solid = /odom track')
        ax.legend(loc='center left',bbox_to_anchor=(1,.5),fontsize=9)
        fig.tight_layout();fig.savefig(dest/f'{name}_six_overlay.png',dpi=145,bbox_inches='tight');plt.close(fig)
        if not preview:
            fig,axs=plt.subplots(2,3,figsize=(16,10),sharex=True,sharey=True)
            for ax,method in zip(axs.flat,methods):
                base(ax)
                r=by.get((name,method))
                if r:
                    folder=Path(r['run_dir']) if r.get('run_dir') else Path('__not_exists__')
                    if not folder.is_absolute():folder=WORKSPACE/folder
                    plan=csv_points(folder/'planned_world.csv','x','y')
                    actual=csv_points(folder/'trajectory.csv','world_x','world_y')
                    if plan:ax.plot(*zip(*plan),ls='--',lw=2,c='#1b77b4',label='Plan')
                    if actual:ax.plot(*zip(*actual),lw=2,c='#e97328',label='/odom')
                    status=r['status']
                else:status='not attempted'
                ax.scatter(*s,s=25,c='lime',edgecolors='black',zorder=5)
                ax.scatter(*t,s=50,c='red',marker='*',edgecolors='black',zorder=5)
                ax.set_title(f'{method}: {status}',fontsize=11)
                if ax.lines:ax.legend(loc='upper right',fontsize=7)
            fig.suptitle(f'{name} | same start / goal / initial yaw / controller')
            fig.tight_layout();fig.savefig(dest/f'{name}_six_panels.png',dpi=115);plt.close(fig)
    if not preview:
        statuses={}
        for case in cases:
            for m in methods:
                row=by.get((case,m))
                statuses[(case,m)]=row['status'] if row else 'not_attempted'
        palette_status={'completed':2,'aborted':1,'planning_failed':0,'not_started':-1,'not_attempted':-1,
                        'reset_failed':0,'exception':0}
        arr=np.array([[palette_status.get(statuses[(c,m)],0) for m in methods] for c in cases])
        cm=ListedColormap(['#dddddd','#d96e64','#f3bd62','#50ad7a'])
        fig,ax=plt.subplots(figsize=(12,max(5,0.55*len(cases)+2)))
        ax.imshow(arr+1,cmap=cm,interpolation='nearest',vmin=0,vmax=3,aspect='auto')
        ax.set_xticks(range(len(methods)),methods);ax.set_yticks(range(len(cases)),list(cases))
        ax.set_title('Gazebo results: green=completed, yellow=aborted, red=failed, gray=not attempted')
        for i,c in enumerate(cases):
            for j,m in enumerate(methods):
                status=statuses[(c,m)]
                ax.text(j,i,{'completed':'OK','aborted':'STOP','planning_failed':'PLAN FAIL',
                             'reset_failed':'RESET FAIL','exception':'ERR','not_attempted':'—'}.get(status,'FAIL'),
                        ha='center',va='center',fontsize=8)
        fig.tight_layout();fig.savefig(dest/'00_case_method_status.png',dpi=160);plt.close(fig)
        fig,axs=plt.subplots(1,3,figsize=(15,5))
        keys=[('elapsed_wall_s','Execution time (s)'),('mean_cross_track_error_m','Mean tracking error (m)'),
              ('measured_distance_m','Measured odom travel (m)')]
        for ax,(key,label) in zip(axs,keys):
            vals=[]
            for method in methods:
                nums=[float(r[key]) for r in records if r['method']==method and r['status']=='completed'
                      and r.get(key) not in (None,'')]
                vals.append(sum(nums)/len(nums) if nums else float('nan'))
            ax.bar(range(len(methods)),[0 if not math.isfinite(v) else v for v in vals],
                   color=[palette[m] for m in methods])
            for i,v in enumerate(vals):
                if not math.isfinite(v):ax.text(i,0,'N/A',ha='center',va='bottom')
            ax.set_xticks(range(len(methods)),methods,rotation=40,ha='right')
            ax.set_ylabel(label);ax.grid(axis='y',alpha=.17)
        fig.suptitle('Completed Gazebo runs ONLY | failures not included in means')
        fig.tight_layout();fig.savefig(dest/'01_completed_run_metrics.png',dpi=150);plt.close(fig)
    return dest



def plot_overview(root, cases, grid):
    """Full-garden overview of reference A* paths for all selected offline cases."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    import numpy as np
    dest=root/'figures';dest.mkdir(parents=True,exist_ok=True)
    image=np.where(grid.raw_blocked,2,np.where(grid.blocked,1,0))
    ext=(grid.origin[0],grid.origin[0]+grid.w*grid.resolution,
         grid.origin[1],grid.origin[1]+grid.h*grid.resolution)
    fig,ax=plt.subplots(figsize=(12,9))
    ax.imshow(image,origin='lower',extent=ext,
              cmap=ListedColormap(['#e8f3e2','#b7b7b7','#303030']),vmin=0,vmax=2,interpolation='nearest')
    colors=plt.get_cmap('tab10').colors
    for idx,(name,c) in enumerate(cases.items()):
        s,t=c['start'],c['goal']
        path=plan_one('A*',grid,s,t)['path']
        clr=colors[idx % len(colors)]
        if path:
            ax.plot(*zip(*path),color=clr,lw=1.8,alpha=.9,
                    label=name)
        ax.scatter(*s,marker='o',s=68,color=clr,edgecolors='black',zorder=12)
        ax.scatter(*t,marker='*',s=120,color=clr,edgecolors='black',zorder=12)
        ax.annotate(f'C{idx+1:02d} S',s,xytext=(2,4),textcoords='offset points',fontsize=7,color=clr)
        ax.annotate(f'C{idx+1:02d} G',t,xytext=(2,4),textcoords='offset points',fontsize=7,color=clr)
    ax.set(title='Full-garden offline C01-C08 reference A* paths (NOT live robot tracks)',
           xlabel='Gazebo World X (m)',ylabel='Gazebo World Y (m)')
    ax.set_aspect('equal')
    ax.legend(loc='center left',bbox_to_anchor=(1.01,.5),fontsize=8)
    fig.tight_layout()
    fig.savefig(dest/'00_full_garden_8_scenarios.png',dpi=155,bbox_inches='tight')
    plt.close(fig)


def main():
    a=parse()
    os.chdir(WORKSPACE)
    world=Path(a.world)
    if not world.is_file():raise SystemExit(f'World SDF missing: {world}')
    follow=PKG/'online'/'follow_gazebo.py'
    if not follow.is_file():raise SystemExit(f'Missing online follower: {follow}')
    cases_all=json.loads(Path(a.case_file).read_text(encoding='utf8')) if a.case_file else CASES
    requested=a.case if a.case else list(cases_all)[:a.cases]
    unknown=[c for c in requested if c not in cases_all]
    if unknown:raise SystemExit(f'Unknown case(s): {unknown}; available: {list(cases_all)}')
    requested=list(dict.fromkeys(requested))
    methods=a.method or list(METHODS)
    grid=read_world(world,resolution=a.resolution,footprint_radius=a.radius,extra_margin=a.margin)
    cases={}
    for name in requested:
        coords=cases_all[name]
        s=tuple(map(float,coords[0]));t=tuple(map(float,coords[1]))
        try:
            sn=grid.snap(s);tn=grid.snap(t)
        except ValueError as exc:
            raise SystemExit(f'Case {name} blocked in current SDF: {exc}')
        yaw=math.atan2(tn[1]-sn[1],tn[0]-sn[0]) if a.heading_mode=='goal' else 0.
        cases[name]={'original_start':s,'original_goal':t,'start':sn,'goal':tn,'yaw':yaw}
        if sn!=s or tn!=t:print(f'[SNAP] {name}: offline benchmark also snaps endpoints: {s}->{sn}, {t}->{tn}',flush=True)
        print(f'[CASE] {name}: start={sn}, goal={tn}, yaw={yaw:.3f} rad, straight={math.dist(sn,tn):.1f}m',flush=True)
    out=Path(a.out) if a.out else PKG/f'gazebo_offline_cases_{datetime.now():%Y%m%d_%H%M%S}'
    out=out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    (out/'logs').mkdir(exist_ok=True)
    (out/'runs').mkdir(exist_ok=True)
    config={'world':str(world.resolve()),'cases':cases,'methods':methods,'seed':a.seed,
            'speed_mps':a.speed,'scan_stop_m':a.scan_stop_m,'radius':a.radius,'margin':a.margin,
            'resolution':a.resolution,'rrt_iterations':a.rrt_iterations,'prm_samples':a.prm_samples,
            'max_seconds':a.max_seconds,'heading_mode':a.heading_mode,
            'note':'Cases copied by import from benchmark.CASES; /odom is not independent Gazebo ground truth; LiDAR 0.1m stop threshold may be below sensor range.'}
    (out/'experiment_config.json').write_text(json.dumps(config,indent=2,ensure_ascii=False),encoding='utf8')
    plot_overview(out,cases,grid)
    if a.dry_run:
        print('\n--- OFFLINE CASE PREVIEW (no ROS / Gazebo) ---',flush=True)
        preview_records=[]
        for name,c in cases.items():
            p=plan_one('A*',grid,c['start'],c['goal'],seed=a.seed,rrt_iterations=a.rrt_iterations,prm_samples=a.prm_samples)
            print(f'{name}: A*={"OK" if p["success"] else "FAIL"}, planned_length={p["length_m"]}',flush=True)
            if p['success']:
                folder=out/'runs'/name/'dryrun_Astar'
                folder.mkdir(parents=True,exist_ok=True)
                with (folder/'planned_world.csv').open('w',newline='') as f:
                    w=csv.writer(f);w.writerow(['x','y']);w.writerows(p['path'])
                preview_records.append({'case':name,'method':'A*','run_dir':str(folder),'status':'dry_run'})
        generate_visualizations(out,cases,['A*'],preview_records,grid,preview=True)
        print('Dry run saved:',out,flush=True)
        return 0
    safety_check()
    records=[]
    completed_count=0
    try:
        for ci,(name,c) in enumerate(cases.items(),1):
            print(f'\n========== Case {ci}/{len(cases)} {name} ========== ',flush=True)
            case_out=out/'runs'/name
            case_out.mkdir(parents=True,exist_ok=True)
            for mi,method in enumerate(methods,1):
                print(f'--- [{mi}/{len(methods)}] {name} | {method} ---',flush=True)
                s,t,yaw=c['start'],c['goal'],c['yaw']
                # The offline benchmark and follower both run the exact same planning code.
                plan=plan_one(method,grid,s,t,seed=a.seed,rrt_iterations=a.rrt_iterations,prm_samples=a.prm_samples)
                record={'case':name,'method':method,'seed':a.seed,
                        'start_x':s[0],'start_y':s[1],'start_yaw_rad':yaw,
                        'goal_x':t[0],'goal_y':t[1],
                        'status':'not_started','reason':'not_started','planning_ms':round(plan['planning_ms'],3),
                        'planned_length_m':plan['length_m'],'run_dir':'','log_file':''}
                log=out/'logs'/f'{name}_{safe_name(method)}.log'
                record['log_file']=str(log)
                if not plan['success']:
                    record.update(status='planning_failed',reason='no_collision_free_path_in_SDF')
                    log.write_text(f'{name} {method} planning failed on SDF\n',encoding='utf8')
                    records.append(record);report_csv(out,records)
                    print('[SKIP] Planner failure recorded (robot stationary)',flush=True)
                    continue
                try:
                    print(f'[RESET] Gazebo robot {s} yaw={yaw:.3f}; path length={plan["length_m"]:.2f}m',flush=True)
                    reset(*s,yaw)
                except Exception as exc:
                    record.update(status='reset_failed',reason=str(exc))
                    log.write_text(str(exc),encoding='utf8')
                    records.append(record);report_csv(out,records)
                    raise RuntimeError(f'Failed to reset model for {name}/{method}; stopping batch') from exc
                adaptive_time=max(75.,min(440.,50.+3.0*plan['length_m']/a.speed))
                max_seconds=a.max_seconds if a.max_seconds is not None else adaptive_time
                cmd=[sys.executable,str(follow),'--world',str(world),'--method',method,
                     '--world-pose',f'{s[0]:.8f}',f'{s[1]:.8f}',f'{yaw:.8f}',
                     '--goal',f'{t[0]:.8f}',f'{t[1]:.8f}',
                     '--speed',str(a.speed),'--scan-stop-m',str(a.scan_stop_m),
                     '--max-seconds',str(max_seconds),
                     '--radius',str(a.radius),'--margin',str(a.margin),
                     '--resolution',str(a.resolution),'--seed',str(a.seed),
                     '--rrt-iterations',str(a.rrt_iterations),'--prm-samples',str(a.prm_samples),
                     '--out',str(case_out)]
                preexisting=set(case_out.glob('*/result.json'))
                print(f'[RUN] {method} time limit {max_seconds:.0f}s; log {log}',flush=True)
                with log.open('w',encoding='utf8') as fp:
                    proc=subprocess.Popen(cmd,stdout=fp,stderr=subprocess.STDOUT,start_new_session=True)
                    try:
                        while proc.poll() is None:
                            time.sleep(.3)
                    except KeyboardInterrupt:
                        proc.send_signal(signal.SIGINT)
                        try:proc.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            proc.terminate()
                            try:proc.wait(timeout=3)
                            except subprocess.TimeoutExpired:proc.kill();proc.wait()
                        raise
                after=list(set(case_out.glob('*/result.json'))-preexisting)
                result={}
                if after:
                    path=sorted(after,key=lambda p:p.stat().st_mtime)[-1]
                    result=json.loads(path.read_text(encoding='utf8'))
                    record['run_dir']=str(path.parent)
                    record.update(status=result.get('status','exception'),reason=result.get('reason','missing_status'),
                                  planning_ms=result.get('planning_ms',record['planning_ms']),
                                  planned_length_m=result.get('planned_length_m',record['planned_length_m']),
                                  elapsed_wall_s=result.get('elapsed_wall_s'),
                                  measured_distance_m=result.get('measured_distance_m'),
                                  mean_cross_track_error_m=result.get('mean_cross_track_error_m'),
                                  max_cross_track_error_m=result.get('max_cross_track_error_m'),
                                  mean_measured_speed_mps=result.get('mean_measured_speed_mps'))
                    result['case']=name
                    path.write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
                else:
                    record.update(status='exception',reason=f'follower_exit_{proc.returncode}_no_result_json')
                records.append(record)
                report_csv(out,records)
                if record['status']=='completed':completed_count+=1
                print(f'[RESULT] {name} {method}: {record["status"]} ({record["reason"]})',flush=True)
                print('[LOG END] '+' | '.join(log.read_text(encoding='utf8',errors='replace').splitlines()[-3:])[-600:],flush=True)
                time.sleep(1)
    except KeyboardInterrupt:
        print('\n[STOP] User interrupted; generating report from completed attempts.',flush=True)
    except Exception as exc:
        print(f'\n[ERROR] {exc}',file=sys.stderr,flush=True)
        traceback.print_exc(limit=2)
    finally:
        report_csv(out,records)
        try:
            images=generate_visualizations(out,cases,methods,records,grid)
            print(f'Figures saved: {images}',flush=True)
        except Exception as exc:
            print('Failed to generate plots:',exc,file=sys.stderr,flush=True)
        n_runs=len(records);expected=len(cases)*len(methods)
        counts={s:sum(r['status']==s for r in records) for s in sorted(set(r['status'] for r in records))}
        (out/'REPORT.txt').write_text(f'Attempts recorded: {n_runs}/{expected}\nCompleted: {completed_count}\nStatuses: {counts}\n'
                   'Note: LiDAR 0.1m stop threshold may be below sensor minimum. /odom tracking is not Gazebo truth.\n',encoding='utf8')
        print(f'\nSUMMARY: {n_runs}/{expected} attempts, completed {completed_count}, statuses {counts}',flush=True)
        print(f'CSV: {out/"all_trials.csv"}',flush=True)
        print(f'Overview image: {out/"figures"/"00_case_method_status.png"}',flush=True)
    return 0 if len(records)==len(cases)*len(methods) else 2


if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,ValueError) as exc:
        print('ERROR:',exc,file=sys.stderr)
        sys.exit(2)
