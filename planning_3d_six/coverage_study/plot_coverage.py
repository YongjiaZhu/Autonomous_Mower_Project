#!/usr/bin/env python3
"""Publication-friendly planning and actual-coverage visualizations. Headless."""
from pathlib import Path
import csv
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap


def _base(ax,d):
    blocked=d['blocked'];lawn=d['lawn'];target=d['target']
    ox,oy=[float(x) for x in d['origin']];r=float(d['resolution'])
    extent=[ox,ox+blocked.shape[1]*r,oy,oy+blocked.shape[0]*r]
    display=np.zeros(blocked.shape,dtype=np.uint8)
    display[lawn]=1;display[target]=2;display[blocked]=3
    ax.imshow(display,origin='lower',extent=extent,interpolation='nearest',
              cmap=ListedColormap(['#f7f7f2','#dce8c5','#a8d6a0','#515a64']),
              vmin=0,vmax=3)
    ax.set_aspect('equal');ax.set_xlabel('Gazebo world X (m)');ax.set_ylabel('Gazebo world Y (m)')
    ax.grid(alpha=.15)
    return extent


def plot_preflight(out):
    out=Path(out);d=np.load(out/'map.npz')
    legs=json.loads((out/'legs.json').read_text());meta=json.loads((out/'plan.json').read_text())
    (out/'figures').mkdir(exist_ok=True)
    fig,ax=plt.subplots(figsize=(12,9),dpi=135)
    _base(ax,d)
    for i,leg in enumerate(legs):
        p=np.array(leg['points'])
        ax.plot(p[:,0],p[:,1],lw=.7 if leg['kind']=='mow' else .9,
                color='#145b96' if leg['kind']=='mow' else '#e58d25',
                alpha=.62 if leg['kind']=='mow' else .80)
    ax.scatter(*meta['start'],s=55,c='#e23b32',marker='*',zorder=6,label='Start')
    ax.plot([],[],color='#145b96',label='BCD mowing strokes')
    ax.plot([],[],color='#e58d25',label='A* transfer segments')
    ax.legend(loc='upper right',fontsize=9)
    ax.set_title(f'BCD + A* / {meta["cell_count"]} cells / {meta["swath_count"]} passes / '
                 f'{meta["planned_route_length_m"]} m\n'
                 f'Virtual planned coverage: {meta["planned_coverage"]["coverage_pct"]:.1f}%')
    fig.tight_layout();fig.savefig(out/'figures'/'01_bcd_astar_route.png');plt.close(fig)
    fig,ax=plt.subplots(figsize=(12,8),dpi=135)
    _base(ax,d)
    cut=np.ma.masked_where(~d['metric_target'],d['planned_cut_count'])
    ax.imshow(cut,origin='lower',extent=_extent(d),cmap='YlGnBu',alpha=.77,interpolation='nearest',vmin=0)
    ax.set_title('Planned blade coverage count (per distinct mowing stroke)')
    fig.tight_layout();fig.savefig(out/'figures'/'02_planned_coverage.png');plt.close(fig)


def _extent(d):
    h,w=d['blocked'].shape;ox,oy=d['origin'];r=float(d['resolution'])
    return [ox,ox+w*r,oy,oy+h*r]


def plot_actual(out):
    out=Path(out);actual=out/'actual_cut_count.npy'
    if not actual.exists():return
    d=np.load(out/'map.npz');count=np.load(actual)
    log=out/'actual_trajectory.csv'
    pts=[]
    if log.exists():
        with log.open(newline='') as f:
            pts=[(float(x['world_x']),float(x['world_y'])) for x in csv.DictReader(f)]
    result=json.loads((out/'result.json').read_text()) if (out/'result.json').exists() else {}
    fig,ax=plt.subplots(figsize=(12,9),dpi=135)
    _base(ax,d)
    if pts:
        a=np.array(pts);ax.plot(a[:,0],a[:,1],color='#f06b22',lw=1.,alpha=.85,label='Measured /odom trajectory')
        ax.legend(loc='upper right')
    ax.set_title(f'MPC executed route: {result.get("status","unknown")} / '
                 f'Virtual blade coverage {result.get("actual_coverage",{}).get("coverage_pct",0)}%')
    fig.tight_layout();fig.savefig(out/'figures'/'03_actual_trajectory.png');plt.close(fig)
    fig,ax=plt.subplots(figsize=(12,8),dpi=135)
    _base(ax,d)
    # Gray area untouched, teal area cut once, deep blue repeated by other strokes.
    pic=np.full(count.shape,np.nan)
    pic[(count==0)&d['metric_target']]=0
    pic[(count==1)&d['metric_target']]=1
    pic[(count>=2)&d['metric_target']]=2
    cmap=ListedColormap(['#e8dad1','#67bdb1','#2b4e94'])
    ax.imshow(np.ma.masked_invalid(pic),origin='lower',extent=_extent(d),cmap=cmap,
              vmin=0,vmax=2,interpolation='nearest',alpha=.9)
    ax.set_title('Virtual mowing: missed / covered once / covered by 2+ distinct strokes')
    fig.tight_layout();fig.savefig(out/'figures'/'04_actual_coverage.png');plt.close(fig)
    kinds=['Planned','Actual'];vals=[result.get('planned_coverage',{}).get('coverage_pct',0),
                                     result.get('actual_coverage',{}).get('coverage_pct',0)]
    fig,ax=plt.subplots(figsize=(7,4),dpi=135)
    ax.bar(kinds,vals,color=['#417c89','#8bbc73']);ax.set_ylim(0,100)
    for i,v in enumerate(vals):ax.text(i,v+2,f'{v:.1f}%',ha='center')
    ax.set_ylabel('Serviceable grass covered (%)');ax.set_title('Coverage quality: plan vs odom execution')
    fig.tight_layout();fig.savefig(out/'figures'/'05_coverage_comparison.png');plt.close(fig)
