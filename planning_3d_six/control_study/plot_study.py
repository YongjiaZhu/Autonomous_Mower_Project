#!/usr/bin/env python3
"""Publication-ready (static) figure suite for A* controller study.
Never treats aborted run as successful; metrics grouped by successful trials only.
"""
import csv
import json
from pathlib import Path
from collections import defaultdict
import math
import numpy as np

PALETTE={'PID':'#2c76a6','PurePursuit':'#e1843f','LQR':'#41a37f','MPC':'#9867b0'}


def read_csv(path):
    if not Path(path).exists():return []
    with Path(path).open(newline='',encoding='utf8') as f:return list(csv.DictReader(f))


def numeric(v):
    try:
        v=float(v)
        return v if math.isfinite(v) else math.nan
    except (ValueError,TypeError):return math.nan


def report(root,cases,rows,controllers):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    root=Path(root);out=root/'figures';out.mkdir(parents=True,exist_ok=True)
    grid=np.load(root/'world_grid.npz')
    blocked=grid['blocked'];raw=grid['raw_blocked'];origin=grid['origin'];ds=float(grid['resolution'])
    image=np.where(raw,2,np.where(blocked,1,0))
    ext=(origin[0],origin[0]+blocked.shape[1]*ds,origin[1],origin[1]+blocked.shape[0]*ds)
    cmap=ListedColormap(['#edf3e8','#c4c4c4','#444444'])
    indexed={(r['case'],r['controller']):r for r in rows}
    def base(ax):
        ax.imshow(image,origin='lower',extent=ext,cmap=cmap,vmin=0,vmax=2,interpolation='nearest')
        ax.set_xlabel('Gazebo World X (m)');ax.set_ylabel('Gazebo World Y (m)')
        ax.set_aspect('equal');ax.grid(alpha=.1)
    for case,c in cases.items():
        reference=read_csv(c['route']);route=[(float(r['x']),float(r['y'])) for r in reference]
        fig,axs=plt.subplots(1,2,figsize=(16,6.8))
        base(axs[0]);base(axs[1])
        for ax in axs:
            ax.plot(*zip(*route),ls='--',lw=2.,c='black',label='Frozen A* path')
            ax.scatter(*c['start'],c='#3aa24c',s=65,zorder=5,edgecolors='black',label='Start')
            ax.scatter(*c['goal'],c='#dd584c',s=100,marker='*',zorder=5,edgecolors='black',label='Goal')
        err_fig,err_ax=plt.subplots(figsize=(10,4.5))
        any_measured=False
        for cont in controllers:
            rec=indexed.get((case,cont))
            if not rec:continue
            track=read_csv(Path(rec['run_dir'])/'trajectory.csv')
            if not track:continue
            pts=[(numeric(v['world_x']),numeric(v['world_y'])) for v in track]
            axs[1].plot(*zip(*pts),lw=1.6,color=PALETTE[cont],
                        label=f'{cont}: {rec["status"]}')
            t=[numeric(v['elapsed_wall_s']) for v in track]
            e=[numeric(v['cross_track_m']) for v in track]
            err_ax.plot(t,e,lw=1.2,color=PALETTE[cont],label=cont)
            any_measured=True
        axs[0].set_title('Frozen A* reference from current SDF')
        axs[1].set_title('Actual /odom trajectories (only attempted runs)')
        for ax in axs:ax.legend(loc='best',fontsize=8)
        fig.suptitle(f'{case}: A* route fixed; 4 different controllers',fontsize=14)
        fig.tight_layout();fig.savefig(out/f'{case}_overlay.png',dpi=150);plt.close(fig)
        if any_measured:
            err_ax.set(title=f'{case}: lateral tracking error',xlabel='Wall time (s)',ylabel='Absolute cross-track error (m)')
            err_ax.grid(alpha=.2);err_ax.legend();err_fig.tight_layout()
            err_fig.savefig(out/f'{case}_tracking_error.png',dpi=155)
        plt.close(err_fig)
    # Successful-only main metrics, while all attempts remain visible in status matrix.
    if not rows:return
    values={'rmse_cross_track_m':('Cross-track RMSE (m)','01_tracking_rmse.png'),
            'elapsed_wall_s':('Elapsed wall time (s)','02_travel_time.png'),
            'measured_distance_m':('Odom path distance (m)','03_driven_distance.png'),
            'mean_control_compute_ms':('Mean controller compute time (ms)','04_compute_time.png'),
            'mean_angular_accel_abs_rps2':('Mean |angular acceleration| (rad/s²)','05_angular_smoothness.png')}
    successes=defaultdict(list)
    for r in rows:
        if r.get('status')=='completed':successes[r['controller']].append(r)
    for key,(ylabel,filename) in values.items():
        averages=[];labels=[];counts=[]
        for c in controllers:
            vals=[numeric(r.get(key)) for r in successes[c]]
            vals=[v for v in vals if math.isfinite(v)]
            averages.append(float(np.mean(vals)) if vals else 0.)
            counts.append(len(vals));labels.append(c)
        fig,ax=plt.subplots(figsize=(8,4.5))
        bars=ax.bar(labels,averages,color=[PALETTE[c] for c in labels])
        for bar,n in zip(bars,counts):
            ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+max(averages+[1.])*0.02,
                    f'n={n}' if n else 'N/A',ha='center',va='bottom',fontsize=9)
        ax.set_ylim(0,max(averages+[.01])*1.20)
        ax.set_ylabel(ylabel)
        ax.set_title('Completed runs only — failures are excluded, not treated as 0')
        ax.grid(axis='y',alpha=.15)
        fig.tight_layout();fig.savefig(out/filename,dpi=150);plt.close(fig)
    status=np.full((len(cases),len(controllers)),-1)
    map_status={'completed':2,'aborted':1,'execution_failed':0,'reset_failed':0,'not_started':0}
    for ci,name in enumerate(cases):
        for k,cont in enumerate(controllers):
            rec=indexed.get((name,cont))
            if rec:
                value=map_status.get(rec['status'],1)
                status[ci,k]=value
    fig,ax=plt.subplots(figsize=(max(8,2.*len(controllers)),max(5,0.50*len(cases)+2)))
    cm=ListedColormap(['#dddddd','#df6868','#efbd56','#4a9b72'])
    ax.imshow(status+1,vmin=0,vmax=3,cmap=cm,interpolation='nearest',aspect='auto')
    ax.set_xticks(range(len(controllers)),labels=controllers)
    ax.set_yticks(range(len(cases)),labels=list(cases))
    for ci,name in enumerate(cases):
        for k,cont in enumerate(controllers):
            rec=indexed.get((name,cont))
            txt={'completed':'OK','aborted':'ABORT','execution_failed':'FAIL',
                 'reset_failed':'RESET'}.get(rec['status'],'FAIL') if rec else 'N/A'
            ax.text(k,ci,txt,ha='center',va='center',fontsize=9,color='black')
    ax.set_title('A* + controller: all attempted statuses | grey=not attempted')
    fig.tight_layout();fig.savefig(out/'00_trial_status.png',dpi=150);plt.close(fig)
    # Explicit successful counts and denominator attempted for each method.
    stats=[]
    for cont in controllers:
        attempted=[r for r in rows if r['controller']==cont]
        ok=[r for r in attempted if r['status']=='completed']
        stats.append((cont,len(ok),len(attempted)))
    with (root/'controller_summary.csv').open('w',newline='',encoding='utf8') as f:
        writer=csv.writer(f)
        writer.writerow(['controller','successes','attempts','success_rate_pct',
                         'mean_rmse_m_success_only','mean_time_s_success_only','mean_compute_ms_success_only'])
        for c,n,total in stats:
            sc=successes[c]
            def avg(key):
                nums=[numeric(r.get(key)) for r in sc]
                nums=[v for v in nums if math.isfinite(v)]
                return round(sum(nums)/len(nums),4) if nums else 'N/A'
            writer.writerow([c,n,total,round(n/max(total,1)*100,1) if total else 'N/A',
                             avg('rmse_cross_track_m'),avg('elapsed_wall_s'),avg('mean_control_compute_ms')])
    from dashboard import make_dashboard
    make_dashboard(root,cases,rows,controllers)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--results',required=True)
    a=parser.parse_args()
    root=Path(a.results).resolve()
    config=json.loads((root/'config.json').read_text(encoding='utf8'))
    rows=read_csv(root/'all_trials.csv')
    cases={k:dict(start=v['start'],goal=v['goal'],yaw=v['yaw'],route=v['reference'])
           for k,v in config['cases'].items()}
    report(root,cases,rows,config['controllers'])
    print('Figures:',root/'figures')
