#!/usr/bin/env python3
"""Plot planned vs actual Gazebo trajectory and lateral tracking error."""
import argparse
import csv
import json
from pathlib import Path


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--folder',required=True)
    a=ap.parse_args()
    folder=Path(a.folder)
    info=json.loads((folder/'result.json').read_text())
    with (folder/'planned_world.csv').open(newline='') as f:
        plan=list(csv.DictReader(f))
    with (folder/'trajectory.csv').open(newline='') as f:
        track=list(csv.DictReader(f))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    import numpy as np
    fig,axs=plt.subplots(1,2,figsize=(13,5.6))
    world_grid=Path(info['grid_npz'])
    if world_grid.is_file():
        data=np.load(world_grid)
        raw=data['raw_blocked'];blocked=data['blocked'];origin=data['origin'];resolution=float(data['resolution'])
        image=np.where(raw,2,np.where(blocked,1,0))
        ext=(origin[0],origin[0]+blocked.shape[1]*resolution,origin[1],origin[1]+blocked.shape[0]*resolution)
        axs[0].imshow(image,origin='lower',extent=ext,
                      cmap=ListedColormap(['#eaf4e6','#bbbbbb','#3a3a3a']),interpolation='nearest')
    axs[0].plot([float(p['x']) for p in plan],[float(p['y']) for p in plan],'-',label='Planned',lw=2)
    if track:
        axs[0].plot([float(p['world_x']) for p in track],[float(p['world_y']) for p in track],'-',label='Measured odom trajectory',lw=1.5)
    axs[0].plot(float(plan[0]['x']),float(plan[0]['y']),'go',ms=8,label='Start')
    axs[0].plot(float(plan[-1]['x']),float(plan[-1]['y']),'r*',ms=12,label='Goal')
    axs[0].axis('equal');axs[0].set(xlabel='Gazebo World X (m)',ylabel='Gazebo World Y (m)',title=f'{info["method"]} planned vs measured')
    axs[0].legend(fontsize=8,loc='best')
    if track:
        t=[float(p['elapsed_wall_s']) for p in track]
        axs[1].plot(t,[float(p['cross_track_m']) for p in track],label='Cross-track error (m)')
        axs[1].plot(t,[float(p['measured_speed_mps']) for p in track],label='Odom speed (m/s)',alpha=.8)
        axs[1].plot(t,[float(p['command_speed_mps']) for p in track],label='Command (m/s)',alpha=.8)
        axs[1].legend(fontsize=9)
    axs[1].set(xlabel='Elapsed wall time (s)',ylabel='Value',title=f'Status: {info["status"]} | reason: {info["reason"]}')
    axs[1].grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(folder/'trajectory_comparison.png',dpi=160)
    plt.close(fig)
    print('Saved:',folder/'trajectory_comparison.png')

if __name__=='__main__':main()
