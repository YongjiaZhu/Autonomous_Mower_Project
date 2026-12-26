#!/usr/bin/env python3
"""Plot reproducible diagnostics from 415X six-planner benchmark runs.csv.

No ROS/Gazebo needed: charts are generated from saved real experiment results.
Failed runs remain in success rate and time, and are never assigned fake length.
"""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ORDER = ('Dijkstra', 'A*', 'Theta*', 'Hybrid A*', 'RRT*', 'PRM')


def val(row, key):
    try:
        v=float(row.get(key,''))
        return v if math.isfinite(v) else np.nan
    except (TypeError, ValueError):
        return np.nan


def fmt(v, d=2):
    return f'{v:.{d}f}' if np.isfinite(v) else 'N/A'


def save(fig, out, filename):
    fig.savefig(out / filename, dpi=160, bbox_inches='tight')
    plt.close(fig)


def simplebar(names, y, title, ylabel, path, labels=None, percent=False, log=False):
    fig,ax=plt.subplots(figsize=(10,5.4))
    xx=np.arange(len(names))
    y=np.asarray(y, dtype=float)
    valid=np.isfinite(y)
    bars=ax.bar(xx[valid],y[valid],width=.65)
    ax.set_xticks(xx, names, rotation=16, ha='right')
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(axis='y', alpha=.2)
    ax.set_axisbelow(True)
    if percent:ax.set_ylim(0,108)
    if log and np.all(y[valid]>0):ax.set_yscale('log')
    for i,b in zip(np.where(valid)[0],bars):
        value=y[i]
        label=(labels[i] if labels is not None else fmt(value,1))
        ax.annotate(label, (b.get_x()+b.get_width()/2,b.get_height()),
                    xytext=(0,5),textcoords='offset points',ha='center',va='bottom',fontsize=9)
    for i in np.where(~valid)[0]:
        ax.text(i, .06 if percent else 0, 'N/A',ha='center',va='bottom',fontsize=9)
    fig.tight_layout();save(fig,path[0],path[1])


def main():
    p=argparse.ArgumentParser(description='Draw 415X six-planner performance charts from runs.csv (no re-run)')
    p.add_argument('--input',default='planning_3d_six/current_results/runs.csv')
    p.add_argument('--out',default=None)
    args=p.parse_args()
    src=Path(args.input).expanduser().resolve()
    if not src.is_file():p.error(f'missing {src}; run benchmark first')
    out=Path(args.out).expanduser().resolve() if args.out else src.parent / 'metrics'
    out.mkdir(parents=True,exist_ok=True)
    with src.open(newline='',encoding='utf-8-sig') as f: rows=list(csv.DictReader(f))
    if not rows:p.error('runs.csv has no data')
    needed={'case','seed','method','success','length_m','planning_ms','turn_count','min_obstacle_gap_m','expanded'}
    missing=needed-set(rows[0])
    if missing:p.error(f'runs.csv missing fields: {sorted(missing)}')
    names=[n for n in ORDER if any(r['method']==n for r in rows)]
    names += [n for n in sorted({r['method'] for r in rows}) if n not in names]
    grouped={n:[r for r in rows if r['method']==n] for n in names}
    succ=lambda r:r['success'].strip().lower() in ('true','1','yes')
    ok={n:[r for r in grouped[n] if succ(r)] for n in names}
    num=lambda row,key:val(row,key)
    avg=lambda things,key:float(np.mean([v for r in things if np.isfinite(v:=num(r,key))])) if any(np.isfinite(num(r,key)) for r in things) else np.nan
    median=lambda things,key:float(np.median([v for r in things if np.isfinite(v:=num(r,key))])) if any(np.isfinite(num(r,key)) for r in things) else np.nan
    counts=[len(grouped[n]) for n in names]
    success_pct=[len(ok[n])/max(1,len(grouped[n]))*100 for n in names]
    simplebar(names,success_pct,'Planning success rate (all attempts)','Success rate (%)',(out,'01_success_rate.png'),
              labels=[f'{len(ok[n])}/{len(grouped[n])}' for n in names],percent=True)
    simplebar(names,[avg(ok[n],'length_m') for n in names],
              'Mean path length (successful runs ONLY)','Path length (m)',(out,'02_path_length.png'),
              labels=[f'{fmt(avg(ok[n],"length_m"))}\nn={len(ok[n])}' if ok[n] else 'N/A' for n in names])
    simplebar(names,[median(grouped[n],'planning_ms') for n in names],
              'Median planning compute time (all attempts)','Compute time (ms)',(out,'03_compute_time.png'))
    simplebar(names,[avg(ok[n],'turn_count') for n in names],
              'Mean turn count (successful paths)','Number of turns',(out,'04_turn_count.png'))
    simplebar(names,[avg(ok[n],'min_obstacle_gap_m') for n in names],
              'Mean minimum obstacle gap (successful paths)','Gap beyond footprint radius (m)',
              (out,'05_obstacle_gap.png'))
    simplebar(names,[median(grouped[n],'expanded') for n in names],
              'Median reported search effort (all attempts)','Expanded / sampled count (algorithm-specific)',
              (out,'06_search_effort.png'))

    # Theoretical idealized constant-speed travel times ONLY, not measured robot motion.
    speeds=[0.5,1.0,2.0]
    fig,ax=plt.subplots(figsize=(10,5.5))
    x=np.arange(len(names));barwidth=.24
    for j,speed in enumerate(speeds):
        times=[avg(ok[n],'length_m')/speed if ok[n] else np.nan for n in names]
        ax.bar(x+(j-1)*barwidth,times,barwidth,label=f'{speed:g} m/s')
    ax.set_xticks(x,names,rotation=16,ha='right')
    ax.set_title('Ideal travel time = path length / speed (NOT Gazebo measured)')
    ax.set_ylabel('Ideal travel time (s)');ax.legend();ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.tight_layout();save(fig,out,'07_ideal_travel_time.png')

    cases=list(dict.fromkeys(r['case'] for r in rows))
    matrix=np.full((len(cases),len(names)),np.nan)
    for i,case in enumerate(cases):
        for j,n in enumerate(names):
            subset=[r for r in grouped[n] if r['case']==case]
            if subset:matrix[i,j]=100*sum(succ(r) for r in subset)/len(subset)
    fig,ax=plt.subplots(figsize=(10,max(4, .45*len(cases)+1.9)))
    cmap=plt.get_cmap('viridis').copy();cmap.set_bad('lightgray')
    im=ax.imshow(matrix,aspect='auto',vmin=0,vmax=100,cmap=cmap)
    ax.set_xticks(range(len(names)),names,rotation=20,ha='right')
    ax.set_yticks(range(len(cases)),cases)
    ax.set_title('Per-case success rate (random-seed trials)')
    for i in range(len(cases)):
        for j in range(len(names)):
            v=matrix[i,j]
            if np.isfinite(v):ax.text(j,i,f'{v:.0f}%',ha='center',va='center',color='white' if v<60 else 'black',fontsize=8)
    fig.colorbar(im,ax=ax,label='Success rate (%)',shrink=.85)
    fig.tight_layout();save(fig,out,'08_case_success_heatmap.png')

    # Compare length across cases rather than confusing overall means with scenario diversity.
    fig,ax=plt.subplots(figsize=(max(11,.95*len(cases)+4),5.4))
    for n in names:
        yy=[]
        for case in cases:
            yy.append(avg([r for r in ok[n] if r['case']==case],'length_m'))
        ax.plot(np.arange(len(cases)),yy,marker='o',markersize=4,label=n)
    ax.set_xticks(range(len(cases)),[str(i+1) for i in range(len(cases))])
    ax.set_xlabel('Scenario index (same order as runs.csv)');ax.set_ylabel('Length (m)')
    ax.set_title('Per-case mean path length (successful attempts only)')
    ax.grid(alpha=.25);ax.legend(ncol=3,fontsize=8)
    fig.tight_layout();save(fig,out,'09_case_path_lengths.png')

    # Mean compute vs length, annotate success rates in labels.
    fig,ax=plt.subplots(figsize=(8,6))
    offsets={'Dijkstra':(8,-22),'A*':(8,10),'Theta*':(8,8),'Hybrid A*':(8,7),'RRT*':(-110,8),'PRM':(8,7)}
    for n in names:
        xx=median(grouped[n],'planning_ms');yy=avg(ok[n],'length_m')
        if np.isfinite(xx) and np.isfinite(yy):
            ax.scatter(xx, yy,s=90)
            ax.annotate(f'{n} ({len(ok[n])}/{len(grouped[n])})',(xx,yy),
                        xytext=offsets.get(n,(8,8)),textcoords='offset points',fontsize=9)
    ax.set(xlabel='Median compute time (ms, all attempts)',ylabel='Mean length (m, successes only)',
           title='Planning trade-off: runtime vs path length')
    ax.grid(alpha=.25);fig.tight_layout();save(fig,out,'10_tradeoff_scatter.png')

    report=[f'Source: {src}',f'Runs: {len(rows)}  Cases: {len(cases)}  Methods: {len(names)}',
       'Failures count in success rate/time but are excluded from length, turning and obstacle-gap statistics.',
       'Search effort expanded/sampled counts are algorithm-specific and NOT always directly comparable.',
       'Ideal travel time ignores acceleration, tracking, stopping, collisions and speed constraints.',
       'This is OFFLINE planning from an SDF-derived 2D collision grid, not measured Gazebo driving.',
       'For reliable claims use more cases and repeated seeds (especially randomized methods).','']
    for n in names:
        report.append(f'{n}: successful={len(ok[n])}/{len(grouped[n])}, '
                      f'mean_length_m={fmt(avg(ok[n],"length_m"))}, '
                      f'median_compute_ms={fmt(median(grouped[n],"planning_ms"))}')
    (out/'REPORT.txt').write_text('\n'.join(report)+'\n',encoding='utf-8')
    files=list(sorted(out.glob('*.png')))
    print('Saved',len(files),'performance charts to:',out)
    for f in files:print(' ',f.name)
    print('Method successes:', ', '.join(f'{n} {len(ok[n])}/{len(grouped[n])}' for n in names))
    print('Track plots (already generated by benchmark):',src.parent)

if __name__=='__main__':main()
