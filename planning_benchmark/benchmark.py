#!/usr/bin/env python3
"""Compare A*, Dijkstra and RRT* on the user's fixed SLAM occupancy map.

Use ONLY measured free pixels. Unknown (205) is not traversable.
All output uses fixed same start/goal and 0.30 m default clearance.
No ROS topics or robot velocity commands are issued.
"""
from __future__ import annotations
import argparse
import csv
import heapq
import math
import os
from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

MOVES = [(-1,0,1.0),(1,0,1.0),(0,-1,1.0),(0,1,1.0),
         (-1,-1,math.sqrt(2)),(-1,1,math.sqrt(2)),(1,-1,math.sqrt(2)),(1,1,math.sqrt(2))]


def read_yaml(path):
    # The exported ROS map YAML is key: value; avoid requiring PyYAML.
    lines = {}
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        if ':' in line and not line.lstrip().startswith('#'):
            k,v=line.split(':',1);lines[k.strip()]=v.strip().strip('"').strip("'")
    return lines


def read_map(yaml_path):
    props=read_yaml(yaml_path)
    res=float(props['resolution'])
    ox,oy,theta=map(float,props['origin'].strip('[]').split(','))
    if abs(theta)>1e-9: raise ValueError('This version requires map origin yaw=0')
    img=np.asarray(Image.open(Path(yaml_path).parent/props['image']).convert('L'))
    # SLAM Toolbox trinary export: 254 free, 205 unknown, 0 obstacle.
    unknown=(img==205)
    free=(img>=250)&(~unknown)
    obstacles=(~free)
    dist=distance_transform_edt(free)*res
    return img,free,unknown,dist,res,(ox,oy)


def to_xy(rc,shape,res,origin):
    r,c=rc
    return (origin[0]+(c+0.5)*res,origin[1]+(shape[0]-r-0.5)*res)


def astar(safe,start,goal,res,heuristic=True):
    h,w=safe.shape
    sr,sc=map(int,start);gr,gc=map(int,goal)
    if not safe[sr,sc] or not safe[gr,gc]:return None,0
    inf=float('inf')
    g=np.full((h,w),np.inf,dtype=np.float64)
    prev=np.full((h,w),-1,dtype=np.int64)
    g[sr,sc]=0.0
    heap=[];counter=0
    def heuristic_fun(r,c):return math.hypot(r-gr,c-gc) if heuristic else 0.0
    heapq.heappush(heap,(heuristic_fun(sr,sc),counter,sr,sc));expanded=0
    while heap:
        f,_,r,c=heapq.heappop(heap)
        if f>g[r,c]+heuristic_fun(r,c)+1e-8: continue
        expanded+=1
        if r==gr and c==gc:
            path=[];idx=r*w+c
            while idx>=0:
                path.append((idx//w,idx%w))
                idx=int(prev[path[-1]])
            path.reverse()
            return np.array(path,dtype=np.int32),expanded
        for dr,dc,cost in MOVES:
            rr,cc=r+dr,c+dc
            if not (0<=rr<h and 0<=cc<w) or not safe[rr,cc]:continue
            if dr!=0 and dc!=0 and (not safe[r,cc] or not safe[rr,c]):continue
            nd=g[r,c]+cost
            if nd+1e-9<g[rr,cc]:
                g[rr,cc]=nd; prev[rr,cc]=r*w+c
                counter+=1;heapq.heappush(heap,(nd+heuristic_fun(rr,cc),counter,rr,cc))
    return None,expanded


def collision_free(p,q,safe):
    """Grid pixel-center segment collision, conservative around diagonal pixel transitions."""
    h,w=safe.shape
    length=float(np.linalg.norm(q-p))
    count=max(1,int(math.ceil(length*3))) # sample at ~0.33 pixels
    last=None
    for t in np.linspace(0.0,1.0,count+1):
        pt=p+(q-p)*t
        r,c=np.rint(pt).astype(int)
        if not(0<=r<h and 0<=c<w) or not safe[r,c]:return False
        if last is not None:
            dr=r-last[0];dc=c-last[1]
            if abs(dr)==1 and abs(dc)==1:
                if not safe[last[0],c] or not safe[r,last[1]]:return False
        last=(r,c)
    return True


def rrt_star(safe,start,goal,res,iterations=3500,seed=42):
    """2D continuous RRT* with finite-radius neighbor rewiring and propagated costs.
    Stops after iterations. Approximate paths, stochastic and not guaranteed optimal.
    """
    rng=np.random.default_rng(seed)
    walk=np.argwhere(safe)
    start=np.asarray(start,dtype=float);goal=np.asarray(goal,dtype=float)
    nodes=[start.copy()]
    parents=[-1];costs=[0.0];children=[set()]
    step_px=0.70/res
    near_px=1.25/res
    for i in range(iterations):
        if rng.random()<.20: target=goal.copy()
        else: target=walk[int(rng.integers(len(walk)))].astype(float)
        arr=np.asarray(nodes)
        dists=np.linalg.norm(arr-target,axis=1)
        idx=int(np.argmin(dists))
        if dists[idx]<1e-8:continue
        vec=(target-nodes[idx])/dists[idx]
        q=nodes[idx]+vec*min(step_px,dists[idx])
        if not collision_free(nodes[idx],q,safe):continue
        vicinity=np.where(np.linalg.norm(arr-q,axis=1)<=near_px)[0]
        best=idx;bestcost=costs[idx]+np.linalg.norm(nodes[idx]-q)
        for j in vicinity:
            j=int(j)
            val=costs[j]+np.linalg.norm(nodes[j]-q)
            if val+1e-8<bestcost and collision_free(nodes[j],q,safe):
                bestcost=val;best=j
        new_id=len(nodes)
        nodes.append(q);parents.append(best);costs.append(bestcost);children.append(set())
        children[best].add(new_id)
        for j in vicinity:
            j=int(j)
            val=bestcost+np.linalg.norm(nodes[j]-q)
            if val+1e-8>=costs[j] or j==best:continue
            # prevent cycle: j must not be an ancestor of new node
            ancestor=best;cycle=False
            while ancestor!=-1:
                if ancestor==j:cycle=True;break
                ancestor=parents[ancestor]
            if cycle or not collision_free(q,nodes[j],safe):continue
            old=parents[j]
            if old>=0:children[old].remove(j)
            parents[j]=new_id;children[new_id].add(j)
            delta=val-costs[j]
            stack=[j]
            while stack:
                cur=stack.pop();costs[cur]+=delta
                stack.extend(children[cur])
    # Any tree node with unobstructed segment to goal can complete a path.
    best_id=None;bestcost=float('inf')
    for j,p in enumerate(nodes):
        if np.linalg.norm(p-goal)>2.0/res:continue
        candidate=costs[j]+np.linalg.norm(p-goal)
        if candidate<bestcost and collision_free(p,goal,safe):
            bestcost=candidate;best_id=j
    if best_id is None:return None,len(nodes)
    path=[goal]
    cur=best_id
    while cur!=-1:
        path.append(nodes[cur]);cur=parents[cur]
    return np.array(path[::-1]),len(nodes)


def path_length(path,res):
    return float(np.linalg.norm(np.diff(path.astype(float),axis=0),axis=1).sum()*res)


def select_pair(safe,dist,comp_mask,seed):
    """Find reachable, sufficiently separated same-component endpoints.
    Prefer obstructed direct line (nontrivial planning). No manual cherry-picking.
    """
    rng=np.random.default_rng(seed)
    candidates=np.argwhere(comp_mask & (dist>=0.48))
    if len(candidates)<20:candidates=np.argwhere(comp_mask)
    subset=candidates[rng.choice(len(candidates),min(260,len(candidates)),replace=False)]
    for min_dist,max_dist in [(170,270),(130,300),(90,310),(70,400)]:
        for _ in range(2200):
            i,j=rng.integers(len(subset),size=2)
            s=subset[i];g=subset[j]
            d=np.linalg.norm(s-g)
            if min_dist<=d<=max_dist and not collision_free(s.astype(float),g.astype(float),safe):
                return tuple(map(int,s)),tuple(map(int,g))
    # fallback: any two well-separated points in same component
    s=subset[0];g=max(subset,key=lambda p:np.linalg.norm(p-s))
    return tuple(map(int,s)),tuple(map(int,g))


def write_case_plot(img,safe,case_label,paths,start,goal,res,origin,clearance,path):
    H,W=img.shape
    ox,oy=origin
    fig,ax=plt.subplots(figsize=(8,9),dpi=155)
    ax.imshow(img,cmap='gray',vmin=0,vmax=255,
              extent=[ox,ox+W*res,oy,oy+H*res],origin='upper',interpolation='nearest')
    styles=[('A*','C0'),('Dijkstra','C1'),('RRT*','C3')]
    for label,color in styles:
        route=paths.get(label)
        if route is None:continue
        xy=np.array([to_xy(pt,img.shape,res,origin) for pt in route])
        ax.plot(xy[:,0],xy[:,1],color=color,lw=1.6,alpha=.9,label=label)
    sx,sy=to_xy(start,img.shape,res,origin);gx,gy=to_xy(goal,img.shape,res,origin)
    ax.scatter([sx],[sy],s=55,marker='o',c='limegreen',edgecolors='black',zorder=5,label='Start')
    ax.scatter([gx],[gy],s=65,marker='X',c='red',edgecolors='black',zorder=5,label='Goal')
    ax.set_title(f'{case_label} | known free only | clearance {clearance:.2f} m')
    ax.set_xlabel('Map X (m)');ax.set_ylabel('Map Y (m)')
    ax.legend(loc='upper right',fontsize=8)
    ax.grid(alpha=.14);ax.set_aspect('equal')
    fig.tight_layout();fig.savefig(path);plt.close(fig)


def make_summary(img,free,unknown,dist,res,outdir,clearance):
    total=img.size;occ=total-int(free.sum())-int(unknown.sum())
    with open(outdir/'map_quality.txt','w',encoding='utf-8') as f:
        f.write(f'Map raster: {img.shape[1]} x {img.shape[0]}\n'
                f'Resolution: {res:.7f} m/pixel\n'
                f'Map rectangle: {img.shape[1]*res:.2f} x {img.shape[0]*res:.2f} m\n'
                f'Known free: {free.sum()}/{total} = {free.mean()*100:.2f}%\n'
                f'Occupied: {occ}/{total} = {occ/total*100:.2f}%\n'
                f'Unknown: {unknown.sum()}/{total} = {unknown.mean()*100:.2f}%\n'
                f'Clearance: {clearance} m (experiment assumption, not measured robot radius)\n'
                'NOTE: map displays rotated, overlapping outlines; validate SLAM accuracy before real execution.\n'
                'NOTE: percent uses full PGM rectangle, NOT lawn ROI.\n')


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--map',default=str(Path(__file__).parent/'garden_both_latest.yaml'))
    p.add_argument('--out',default=str(Path(__file__).parent/'results'))
    p.add_argument('--clearance',type=float,default=.30)
    p.add_argument('--rrt-iterations',type=int,default=3000)
    p.add_argument('--speed',type=float,default=.6,help='theoretical constant speed, >0; not a simulator command')
    a=p.parse_args()
    if a.speed<=0:raise SystemExit('--speed must be positive for time estimate (0 m/s means stationary)')
    out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    img,free,unknown,dist,res,origin=read_map(a.map)
    safe=dist>=a.clearance
    labs,n=label(safe,np.ones((3,3),dtype=int))
    sizes=np.bincount(labs.ravel());sizes[0]=0
    largest=np.argsort(sizes)[::-1][:2]
    make_summary(img,free,unknown,dist,res,out,a.clearance)
    all_rows=[]
    for idx,cid in enumerate(largest):
        if sizes[cid]<500:continue
        start,goal=select_pair(safe,dist,labs==cid,seed=123+idx)
        xy_s=to_xy(start,img.shape,res,origin);xy_g=to_xy(goal,img.shape,res,origin)
        print(f'Case {idx+1}: component {cid} ({sizes[cid]} cells); start={xy_s}, goal={xy_g}',flush=True)
        paths={}
        for name in ['A*','Dijkstra','RRT*']:
            tic=time.perf_counter()
            if name=='A*':route,expanded=astar(safe,start,goal,res,True)
            elif name=='Dijkstra':route,expanded=astar(safe,start,goal,res,False)
            else:route,expanded=rrt_star(safe,start,goal,res,iterations=a.rrt_iterations,seed=42+idx)
            dt=(time.perf_counter()-tic)*1000
            length=path_length(route,res) if route is not None else None
            row=dict(case=idx+1,connected_component=int(cid),algorithm=name,
                     start_x=round(xy_s[0],3),start_y=round(xy_s[1],3),
                     goal_x=round(xy_g[0],3),goal_y=round(xy_g[1],3),
                     path_length_m=round(length,3) if length is not None else 'FAILED',
                     planning_time_ms=round(dt,2),explored_or_tree_nodes=expanded,
                     ideal_travel_s=round(length/a.speed,2) if length is not None else 'FAILED')
            print(f'  {name}: length={length}, time={dt:.2f}ms, nodes={expanded}',flush=True)
            paths[name]=route
            all_rows.append(row)
        write_case_plot(img,safe,f'Case {idx+1}',paths,start,goal,res,origin,a.clearance,out/f'case_{idx+1}_paths.png')
    with open(out/'benchmark.csv','w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(all_rows[0]));w.writeheader();w.writerows(all_rows)
    sweep=[]
    for row in all_rows:
        if isinstance(row['path_length_m'],str):continue
        for speed in [0.3,0.6,1.0,1.5,2.0,3.0]:
            sweep.append({'case':row['case'],'algorithm':row['algorithm'],
                          'speed_mps':speed,'ideal_travel_s':round(row['path_length_m']/speed,2)})
    with open(out/'speed_sweep_ideal_only.csv','w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=['case','algorithm','speed_mps','ideal_travel_s']);w.writeheader();w.writerows(sweep)
    print('Written:',out.resolve())
    print('Map quality plus benchmark.csv and overlaid path PNG files.',flush=True)

if __name__=='__main__':main()
