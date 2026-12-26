#!/usr/bin/env python3
"""Aggregate independent Gazebo trials; do not count estimated time as actual time."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--results',default='planning_3d_six/gazebo_results')
    a=ap.parse_args()
    folder=Path(a.results)
    trials=[]
    for file in sorted(folder.glob('*/result.json')):
        data=json.loads(file.read_text(encoding='utf-8'))
        if data['status']!='dry_run':trials.append(data)
    if not trials:
        print('尚无 Gazebo 实际运行记录。请先成功执行 follow_gazebo.py 一次。')
        return
    fields=['method','seed','status','reason','world_pose','goal','planned_length_m',
            'planning_ms','elapsed_wall_s','measured_distance_m',
            'mean_cross_track_error_m','max_cross_track_error_m','mean_measured_speed_mps']
    with (folder/'gazebo_trials.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=fields)
        writer.writeheader()
        for data in trials:writer.writerow({k:data.get(k,'') for k in fields})
    names=['Dijkstra','A*','Theta*','Hybrid A*','RRT*','PRM']
    grouped=defaultdict(list)
    for row in trials:grouped[row['method']].append(row)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(12,9))
    for ax,metric,title in [(axes[0,0],'elapsed_wall_s','Gazebo elapsed wall time (s)'),
                            (axes[0,1],'mean_cross_track_error_m','Mean tracking error (m)'),
                            (axes[1,0],'measured_distance_m','Measured travelled distance (m)')]:
        vals=[]
        for name in names:
            good=[r for r in grouped[name] if r['status']=='completed' and r.get(metric) is not None]
            vals.append(sum(r[metric] for r in good)/len(good) if good else float('nan'))
        ax.bar(names,vals);ax.tick_params(axis='x',labelrotation=30);ax.set_title(title)
        ax.grid(axis='y',alpha=.2)
    ax=axes[1,1]
    success=[sum(r['status']=='completed' for r in grouped[n]) for n in names]
    total=[len(grouped[n]) for n in names]
    ax.bar(names,[100*s/t if t else float('nan') for s,t in zip(success,total)])
    ax.tick_params(axis='x',labelrotation=30)
    ax.set(ylim=(0,105),title='Gazebo tracking task completion (%)')
    for i,(s,t) in enumerate(zip(success,total)):
        ax.text(i,4,f'{s}/{t}',ha='center',fontsize=9)
    fig.suptitle('Gazebo controller performance (completed trials only for continuous metrics)')
    fig.tight_layout();fig.savefig(folder/'gazebo_performance_summary.png',dpi=160);plt.close(fig)
    print('Saved:',folder/'gazebo_performance_summary.png')
    print('Saved:',folder/'gazebo_trials.csv')
    if len(trials)<6:print('警告：当前只有少量实验，不能得出六算法最终排名。')

if __name__=='__main__':main()
