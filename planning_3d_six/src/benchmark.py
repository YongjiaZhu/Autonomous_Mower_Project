#!/usr/bin/env python3
"""Reproducible six-planner benchmark using a Gazebo SDF world as ground truth.
No ROS runtime is required for offline planning; map uses SDF collision models.
"""
import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
from world import read_world
from planners import METHODS,plan_one

CASES={
    'C01_cross_hedge_west':((-8.8,-7.4),(-8.6,7.2)),
    'C02_cross_hedge_east':((8.8,-7.7),(8.7,7.1)),
    'C03_north_lateral':((-10.2,7.2),(10.2,7.1)),
    'C04_south_lateral':((-10.2,-6.3),(10.4,-6.3)),
    'C05_diagonal':((-8.9,8.3),(8.7,-8.3)),
    'C06_flowerbed_detour':((2.2,-7.3),(7.5,-2.3)),
    'C07_center_to_dock':((.2,1.4),(-8.5,-8.2)),
    'C08_cross_hedge_return':((6.8,8.0),(-6.8,-8.0)),
}


def figures(g, results, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    names=['Dijkstra','A*','Theta*','Hybrid A*','RRT*','PRM']
    grouped=defaultdict(list)
    for r in results:
        if r['seed']==0: grouped[r['case']].append(r)
    for case,items in grouped.items():
        fig, ax=plt.subplots(figsize=(11,8))
        mat=np.where(g.raw_blocked,2,np.where(g.blocked,1,0))
        ext=(g.origin[0],g.origin[0]+g.w*g.resolution,g.origin[1],g.origin[1]+g.h*g.resolution)
        ax.imshow(mat,origin='lower',extent=ext,cmap=ListedColormap(['#e6f2dc','#a9a9a9','#252525']),interpolation='nearest',vmin=0,vmax=2)
        for method in names:
            r=next((i for i in items if i['method']==method),None)
            if not r:continue
            path=r.get('_path')
            if path:
                p=np.asarray(path)
                ax.plot(p[:,0],p[:,1],lw=1.5,label=f'{method}: {r["length_m"]:.1f}m')
            else:
                ax.plot([],[],label=f'{method}: failed',ls='--')
        if items:
            start=items[0]['start'];goal=items[0]['goal']
            ax.scatter(*start,marker='o',s=100,c='#169a46',edgecolors='black',zorder=10)
            ax.scatter(*goal,marker='*',s=170,c='#f15b3f',edgecolors='black',zorder=10)
        ax.set(xlabel='Gazebo world X (m)',ylabel='Gazebo world Y (m)',title=f'{case}: 6 planners | height-aware collision grid')
        ax.set_aspect('equal')
        ax.legend(loc='center left',bbox_to_anchor=(1.02,.5),fontsize=8)
        fig.tight_layout()
        fig.savefig(out/f'{case}.png',dpi=150,bbox_inches='tight')
        plt.close(fig)
    # planning time mean bars only successes; zero if unavailable
    perf=defaultdict(list)
    for r in results:
        if r['success']:perf[r['method']].append(r['planning_ms'])
    fig,ax=plt.subplots(figsize=(10,5))
    ys=[float(np.mean(perf.get(n,[float('nan')]))) for n in names]
    ax.bar(names,ys)
    ax.set_ylabel('Mean planning time (ms), successful runs')
    ax.set_title('Do not compare algorithms using timing alone; note search spaces and constraints')
    fig.tight_layout();fig.savefig(out/'planning_time.png',dpi=150);plt.close(fig)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--world',required=True,help='Your current Gazebo lawn_garden.sdf path')
    ap.add_argument('--out',default='results')
    ap.add_argument('--seeds',type=int,default=2,help='Random trials per case')
    ap.add_argument('--resolution',type=float,default=.20)
    ap.add_argument('--radius',type=float,default=.35)
    ap.add_argument('--margin',type=float,default=.10)
    ap.add_argument('--rrt-iterations',type=int,default=850)
    ap.add_argument('--prm-samples',type=int,default=360)
    ap.add_argument('--cases',type=int,default=8)
    ap.add_argument('--case-file',default=None,help='JSON dictionary: case name -> [[start_x,start_y],[goal_x,goal_y]]')
    ap.add_argument('--bounds',nargs=4,type=float,default=[-11.8,11.8,-9.8,9.8],metavar=('XMIN','XMAX','YMIN','YMAX'))
    ap.add_argument('--no-figures',action='store_true')
    args=ap.parse_args()
    if args.seeds<=0 or args.cases<=0:ap.error('seeds and cases must be positive')
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    g=read_world(args.world,bounds=tuple(args.bounds),resolution=args.resolution,footprint_radius=args.radius,extra_margin=args.margin)
    cases=json.loads(Path(args.case_file).read_text(encoding='utf8')) if args.case_file else CASES
    print(f'Loaded SDF {args.world}; grid={g.w}x{g.h}, collision objects={len(g.labels)}; free cells={int(np.sum(~g.blocked))}')
    np.savez_compressed(out/'world_grid.npz',blocked=g.blocked,raw_blocked=g.raw_blocked,origin=g.origin,resolution=g.resolution,clearance=g.clearance)
    rows=[]
    for ci,(case,(s,t)) in enumerate(list(cases.items())[:args.cases]):
        try:
            start=g.snap(s);goal=g.snap(t)
        except ValueError as e:
            print(f'[SKIP] {case}: {e}');continue
        if start!=s or goal!=t:print(f'[SNAP] {case}: {s}->{start}; {t}->{goal}')
        for seed in range(args.seeds):
            for method in METHODS:
                r=plan_one(method,g,start,goal,seed=seed,rrt_iterations=args.rrt_iterations,prm_samples=args.prm_samples)
                # Record each of three speed assumptions as an analytical estimate,
                # not a Gazebo measured travel time.
                d=r['length_m']
                row=dict(case=case,seed=seed,method=method,success=r['success'],
                         length_m=d,planning_ms=round(r['planning_ms'],3),
                         turn_count=r['turn_count'],min_clearance_m=r['min_clearance_m'],
                         expanded=r['expanded'],min_obstacle_gap_m=(max(0.,r['min_clearance_m']-args.radius) if r['min_clearance_m'] is not None else None),
                         start=list(start),goal=list(goal),
                         estimated_s_0p5=d/.5 if d is not None else None,
                         estimated_s_1p0=d/1.0 if d is not None else None,
                         estimated_s_2p0=d/2.0 if d is not None else None,
                         _path=r['path'])
                rows.append(row)
                print(f'{case} seed={seed} {method:10s} {"OK" if r["success"] else "FAIL"} '
                      f'length={d if d is not None else float("nan"):.2f}m compute={r["planning_ms"]:.1f}ms',flush=True)
        with (out/'live_results.csv').open('w',newline='',encoding='utf8') as f:
            writer=csv.DictWriter(f,fieldnames=[k for k in rows[0] if k!='_path']);writer.writeheader()
            writer.writerows([{k:v for k,v in r.items() if k!='_path'} for r in rows])
    if not rows: raise RuntimeError('No valid experiments; check SDF and scenario bounds')
    cols=[k for k in rows[0] if k!='_path']
    with (out/'runs.csv').open('w',newline='',encoding='utf8') as f:
        w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
        w.writerows([{k:v for k,v in r.items() if k!='_path'} for r in rows])
    summ=[]
    for name in METHODS:
        sub=[r for r in rows if r['method']==name]
        good=[r for r in sub if r['success']]
        summ.append(dict(method=name,total=len(sub),successes=len(good),success_pct=100*len(good)/len(sub),
                         mean_length_m=float(np.mean([r['length_m'] for r in good])) if good else None,
                         median_compute_ms=float(np.median([r['planning_ms'] for r in sub])),
                         mean_compute_ms=float(np.mean([r['planning_ms'] for r in sub]))))
    with (out/'summary.csv').open('w',newline='',encoding='utf8') as f:
        w=csv.DictWriter(f,fieldnames=list(summ[0]));w.writeheader();w.writerows(summ)
    (out/'experiment_config.json').write_text(json.dumps(dict(world=str(Path(args.world).resolve()),
                 radius=args.radius,margin=args.margin,resolution=args.resolution,
                 seeds=args.seeds,rrt_iterations=args.rrt_iterations,prm_samples=args.prm_samples,
                 bounds=args.bounds,case_file=args.case_file,
                 note='Ground-truth SDF collision model, not SLAM and not measured Gazebo trajectory'),indent=2),encoding='utf8')
    if not args.no_figures:figures(g,rows,out)
    print('\nSaved all experiments to:',out.resolve())
    for s in summ:print(s)

if __name__=='__main__':main()
