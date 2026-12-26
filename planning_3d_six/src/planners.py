"""Six planners under a shared static collision checker.
All paths are in Gazebo world XY meters. Hybrid A* additionally enforces a
configured minimum turning radius (differential-drive machines can pivot,
so this is a *smooth-driving* constraint rather than a hard physical limit).
"""
import heapq
import math
import time
import numpy as np
from scipy.spatial import cKDTree

MOVES=((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1))


def length(path):
    return sum(math.dist(a,b) for a,b in zip(path,path[1:]))


def turn_count(path, threshold_degrees=20):
    n=0
    for a,b,c in zip(path,path[1:],path[2:]):
        u=np.subtract(b,a); v=np.subtract(c,b)
        n1=np.linalg.norm(u); n2=np.linalg.norm(v)
        if n1<1e-8 or n2<1e-8: continue
        angle=math.acos(float(np.clip(np.dot(u,v)/(n1*n2),-1,1)))
        if math.degrees(angle)>=threshold_degrees:n+=1
    return n


def grid_search(g, start, goal, method='astar'):
    sc=g.cell(start); gc=g.cell(goal)
    if not g.valid_cell(sc) or not g.valid_cell(gc):return [],0
    heuristic=lambda rc:math.dist(rc,gc)*g.resolution
    q=[(heuristic(sc) if method!='dijkstra' else 0,0,sc)]
    best={sc:0.}; par={sc:sc}; closed=set(); count=0
    while q:
        _,cost,cur=heapq.heappop(q)
        if cur in closed or cost>best[cur]+1e-9:continue
        closed.add(cur); count+=1
        if cur==gc:
            seq=[cur]
            while cur!=sc:
                cur=par[cur]
                seq.append(cur)
            seq.reverse()
            pts=[g.xy(c) for c in seq]
            # Preserve the grid-center route; replacing its endpoints can make
            # an otherwise safe Theta* shortcut collide with a nearby obstacle.
            if g.line_free(start,pts[0]): pts.insert(0,tuple(start))
            if g.line_free(pts[-1],goal): pts.append(tuple(goal))
            return pts,count
        for dr,dc in MOVES:
            nxt=(cur[0]+dr,cur[1]+dc)
            if not g.valid_cell(nxt) or nxt in closed:continue
            # disallow corner clipping; path is checked against inflated geometry
            if dr and dc and not (g.valid_cell((cur[0]+dr,cur[1])) and g.valid_cell((cur[0],cur[1]+dc))): continue
            if method=='theta' and cur!=sc and g.line_free(g.xy(par[cur]),g.xy(nxt)):
                previous=par[cur]
                tentative=best[previous]+math.dist(g.xy(previous),g.xy(nxt))
                prev=previous
            else:
                tentative=best[cur]+g.resolution*math.hypot(dr,dc)
                prev=cur
            if tentative < best.get(nxt,float('inf'))-1e-9:
                best[nxt]=tentative; par[nxt]=prev
                h=0 if method=='dijkstra' else heuristic(nxt)
                heapq.heappush(q,(tentative+h,tentative,nxt))
    return [],count


def hybrid_astar(g,start,goal,heading=0.0,radius=.70,step=.46,heading_bins=24,max_expansions=50000):
    """Continuous primitive lattice with conservative collision-check and turn penalty."""
    if not(g.valid(start) and g.valid(goal)):return [],0
    def key(st):
        x,y,theta=st
        row,col=g.cell((x,y))
        return(row,col,round((theta%(2*math.pi))/(2*math.pi)*heading_bins)%heading_bins)
    start_state=(start[0],start[1],heading)
    sk=key(start_state)
    h=lambda state:math.dist(state[:2],goal)
    Q=[(h(start_state),0.,0,sk)]
    best={sk:0.}; states={sk:start_state}; parents={sk:None}
    serial=0; n=0; best_finish=None
    while Q and n<max_expansions:
        _,cost,_,k=heapq.heappop(Q)
        if cost>best.get(k,float('inf'))+1e-8:continue
        st=states[k]; x,y,theta=st
        n+=1
        if h(st)<=max(.55,step*1.4) and g.line_free((x,y),goal):
            best_finish=k;break
        # differential-drive smooth-driving primitives, forward and short reverse
        for direction in (1,-1):
            for turn in (-1,0,1):
                ds=step*direction
                dtheta=turn*step/radius*direction
                nx=x+ds*math.cos(theta+dtheta/2)
                ny=y+ds*math.sin(theta+dtheta/2)
                nt=(theta+dtheta+math.pi)%(2*math.pi)-math.pi
                p=(nx,ny)
                if not g.valid(p):continue
                # Check arc with intermediate points, not only straight chord.
                samples=max(5,int(math.ceil(step/(g.resolution*.35))))
                safe=True
                for j in range(1,samples+1):
                    frac=j/samples
                    ax=x+ds*frac*math.cos(theta+frac*dtheta/2)
                    ay=y+ds*frac*math.sin(theta+frac*dtheta/2)
                    if not g.valid((ax,ay)):
                        safe=False;break
                if not safe:continue
                nk=key((nx,ny,nt))
                # modest reverse/turn penalty -- path still measured by true length
                nc=cost+step*(1.+.15*(direction<0)+.07*abs(turn))
                if nc < best.get(nk,float('inf'))-1e-8:
                    best[nk]=nc; states[nk]=(nx,ny,nt); parents[nk]=k
                    serial+=1
                    heapq.heappush(Q,(nc+h((nx,ny,nt)),nc,serial,nk))
    if best_finish is None:return [],n
    rev=[];k=best_finish
    while k is not None:
        rev.append(states[k][:2]);k=parents[k]
    rev.reverse();rev[0]=tuple(start)
    if math.dist(rev[-1],goal)>.001:rev.append(tuple(goal))
    return rev,n


def rrt_star(g,start,goal,seed=0,iterations=850,step=.80,neighbor_radius=1.8,goal_radius=1.8):
    if not(g.valid(start) and g.valid(goal)):return [],0
    rng=np.random.default_rng(seed)
    pts=[tuple(start)];parent=[-1];cost=[0.]
    best_index=None;best_score=float('inf')
    xmin,ymin=g.origin; xmax=xmin+g.w*g.resolution; ymax=ymin+g.h*g.resolution
    for it in range(iterations):
        if rng.random()<.12: sample=tuple(goal)
        else:sample=(rng.uniform(xmin,xmax),rng.uniform(ymin,ymax))
        ar=np.asarray(pts)
        j=int(np.argmin(np.sum((ar-np.asarray(sample))**2,axis=1)))
        nearest=pts[j]
        d=math.dist(nearest,sample)
        if d<1e-6:continue
        t=min(1.,step/d)
        new=(nearest[0]+(sample[0]-nearest[0])*t,
             nearest[1]+(sample[1]-nearest[1])*t)
        if not g.valid(new) or not g.line_free(nearest,new):continue
        neighbors=np.where(np.sum((ar-np.asarray(new))**2,axis=1)<=neighbor_radius**2)[0]
        best_parent=j; cheapest=cost[j]+math.dist(nearest,new)
        for idx in neighbors:
            i=int(idx)
            nc=cost[i]+math.dist(pts[i],new)
            if nc<cheapest and g.line_free(pts[i],new):
                cheapest=nc;best_parent=i
        pts.append(new);parent.append(best_parent);cost.append(cheapest)
        ni=len(pts)-1
        # RRT* tree rewiring, propagate changes to descendants
        for idx in neighbors:
            i=int(idx)
            if i==best_parent:continue
            alt=cheapest+math.dist(new,pts[i])
            if alt+1e-6<cost[i] and g.line_free(new,pts[i]):
                old_cost=cost[i]
                parent[i]=ni;cost[i]=alt
                delta=alt-old_cost
                # propagate rewiring cost to descendants
                pending=[i]
                while pending:
                    cur=pending.pop()
                    for child in range(len(parent)):
                        if parent[child]==cur:
                            cost[child]+=delta;pending.append(child)
        dg=math.dist(new,goal)
        if dg<=goal_radius and g.line_free(new,goal):
            score=cost[ni]+dg
            if score<best_score:best_score=score;best_index=ni
    if best_index is None:
        # can still connect some node to goal if within broader range
        feasible=[(cost[i]+math.dist(p,goal),i) for i,p in enumerate(pts)
                  if math.dist(p,goal)<=max(goal_radius,3.0) and g.line_free(p,goal)]
        if not feasible:return [],len(pts)
        best_index=min(feasible)[1]
    rev=[tuple(goal)];i=best_index
    while i>=0:
        rev.append(pts[i]);i=parent[i]
    rev.reverse()
    return rev,len(pts)


def prm(g,start,goal,seed=0,n_samples=360,k_nearest=13):
    if not(g.valid(start) and g.valid(goal)):return [],0
    rng=np.random.default_rng(seed)
    freecells=np.argwhere(~g.blocked)
    if not len(freecells):return [],0
    sampled=rng.choice(len(freecells), size=min(n_samples,len(freecells)),replace=False)
    pts=[tuple(start),tuple(goal)]+[g.xy(tuple(freecells[i])) for i in sampled]
    arr=np.asarray(pts);tree=cKDTree(arr)
    graph=[[] for _ in pts]
    for i,p in enumerate(pts):
        _, ids=tree.query(p,k=min(k_nearest+1,len(pts)))
        for j in np.atleast_1d(ids):
            j=int(j)
            if i==j:continue
            if g.line_free(pts[i],pts[j]):
                d=math.dist(pts[i],pts[j])
                graph[i].append((j,d));graph[j].append((i,d))
    q=[(math.dist(start,goal),0.,0)];best={0:0};parent={0:-1};visited=set();expanded=0
    while q:
        _,cost,u=heapq.heappop(q)
        if u in visited:continue
        visited.add(u);expanded+=1
        if u==1:
            seq=[]
            while u>=0:
                seq.append(pts[u]);u=parent[u]
            return list(reversed(seq)),expanded
        for v,d in graph[u]:
            new=cost+d
            if new+1e-9<best.get(v,float('inf')):
                best[v]=new;parent[v]=u
                heapq.heappush(q,(new+math.dist(pts[v],goal),new,v))
    return [],expanded


def plan_one(method,g,start,goal,seed=0,rrt_iterations=850,prm_samples=360):
    t0=time.perf_counter()
    if method in ('Dijkstra','A*','Theta*'):
        path,expanded=grid_search(g,start,goal,{'Dijkstra':'dijkstra','A*':'astar','Theta*':'theta'}[method])
    elif method=='Hybrid A*':
        path,expanded=hybrid_astar(g,start,goal,heading=math.atan2(goal[1]-start[1],goal[0]-start[0]))
    elif method=='RRT*':path,expanded=rrt_star(g,start,goal,seed=seed,iterations=rrt_iterations)
    elif method=='PRM':path,expanded=prm(g,start,goal,seed=seed,n_samples=prm_samples)
    else:raise ValueError(f'Unknown method {method}')
    elapsed=(time.perf_counter()-t0)*1000
    # All methods use the same, stricter path collision validity check.
    valid=g.path_ok(path)
    if not valid:path=[]
    min_clearance=min((float(g.clearance[g.cell(p)]) for p in path),default=float('nan'))
    return dict(method=method,success=bool(path),path=path,
                length_m=length(path) if path else None,planning_ms=elapsed,
                turn_count=turn_count(path) if path else None,
                min_clearance_m=min_clearance if path else None, expanded=expanded)

METHODS=('Dijkstra','A*','Theta*','Hybrid A*','RRT*','PRM')
