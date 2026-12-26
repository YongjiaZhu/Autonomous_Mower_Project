"""Convert Gazebo SDF 3-D collision geometry to a height-aware mower C-space.
Coordinates are Gazebo world coordinates. Do not use distorted SLAM maps.
Supported geometry: box/cylinder/sphere; ground plane ignored. Fail-closed on
unknown solid collision type or nonstatic world model.
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt


def parse_pose(text):
    vals = [float(x) for x in (text or '').split()]
    vals += [0.] * (6 - len(vals))
    return vals[:6]


def compose(a, b):
    # yaw planar composition. Assumes SDF's roll and pitch are negligible; validates below.
    c, s = math.cos(a[5]), math.sin(a[5])
    return (a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1],
            a[2] + b[2], a[3] + b[3], a[4] + b[4], a[5] + b[5])


@dataclass
class Grid:
    blocked: np.ndarray  # inflated obstacles, shape [row(y), col(x)]
    raw_blocked: np.ndarray
    origin: tuple
    resolution: float
    clearance: np.ndarray
    labels: list

    @property
    def h(self): return self.blocked.shape[0]

    @property
    def w(self): return self.blocked.shape[1]

    def xy(self, cell):
        r, c = cell
        return (self.origin[0] + (c+.5)*self.resolution,
                self.origin[1] + (r+.5)*self.resolution)

    def cell(self, xy):
        x,y = xy
        return (math.floor((y-self.origin[1])/self.resolution),
                math.floor((x-self.origin[0])/self.resolution))

    def valid_cell(self, rc):
        r,c=rc
        return 0<=r<self.h and 0<=c<self.w and not self.blocked[r,c]

    def valid(self, xy): return self.valid_cell(self.cell(xy))

    def line_free(self, a, b):
        # Sample segment densely; conservative diagonal corner cutoff via rasterized steps
        d=math.dist(a,b)
        steps=max(1,math.ceil(d/(self.resolution*.35)))
        for i in range(steps+1):
            t=i/steps
            if not self.valid((a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t)):
                return False
        return True

    def path_ok(self, path):
        return bool(path) and all(self.valid(p) for p in path) and all(self.line_free(a,b) for a,b in zip(path,path[1:]))

    def snap(self, xy, max_distance=1.5):
        if self.valid(xy): return tuple(xy)
        r,c = self.cell(xy)
        radius=math.ceil(max_distance/self.resolution)
        candidates=[]
        for rr in range(max(0,r-radius), min(self.h,r+radius+1)):
            for cc in range(max(0,c-radius), min(self.w,c+radius+1)):
                if not self.blocked[rr,cc]:
                    p=self.xy((rr,cc)); dd=math.dist(p,xy)
                    if dd<=max_distance: candidates.append((dd,p))
        if not candidates:
            raise ValueError(f'Point {xy} is blocked; no safe place within {max_distance} m')
        return min(candidates)[1]


def read_world(sdf_path, bounds=(-11.8,11.8,-9.8,9.8), resolution=.20,
               footprint_radius=.35, extra_margin=.10, robot_z=(.05,.55)):
    sdf_path=Path(sdf_path)
    root=ET.parse(sdf_path).getroot()
    world=root.find('world')
    if world is None: raise ValueError('Expected <sdf><world>')
    xmin,xmax,ymin,ymax=bounds
    cols=int(math.ceil((xmax-xmin)/resolution))
    rows=int(math.ceil((ymax-ymin)/resolution))
    xs=xmin+(np.arange(cols)+.5)*resolution
    ys=ymin+(np.arange(rows)+.5)*resolution
    X,Y=np.meshgrid(xs,ys)
    raw=np.zeros((rows,cols),dtype=bool)
    labels=[]
    # Built-in fence bounds can trim regions; edge padding accounts for robot footprint.
    for model in world.findall('model'):
        if model.findtext('static','false').strip().lower()!='true':
            # Dynamic objects cannot be treated as known static obstacles.
            raise ValueError(f'World contains dynamic SDF model: {model.get("name")}')
        name=model.get('name','unnamed')
        mp=parse_pose(model.findtext('pose'))
        for link in model.findall('link'):
            lp=compose(mp,parse_pose(link.findtext('pose')))
            for col in link.findall('collision'):
                cp=compose(lp,parse_pose(col.findtext('pose')))
                if abs(cp[3])>.02 or abs(cp[4])>.02:
                    raise ValueError(f'Non-flat rotated collision {name}: 3-D tilted mesh requires voxelizer')
                geo=col.find('geometry')
                if geo is None or not list(geo): raise ValueError(f'No geometry in {name}')
                geom=list(geo)[0]
                gtype=geom.tag
                if gtype=='plane': continue
                zlo,zhi=robot_z
                cx,cy,cz,_,_,yaw=cp
                if gtype=='box':
                    sx,sy,sz=[float(v) for v in geom.findtext('size').split()]
                    objlo,objhi=cz-sz/2,cz+sz/2
                    if objhi<zlo or objlo>zhi: continue
                    DX=X-cx; DY=Y-cy
                    u= math.cos(yaw)*DX+math.sin(yaw)*DY
                    v=-math.sin(yaw)*DX+math.cos(yaw)*DY
                    mask=(np.abs(u)<=sx/2)&(np.abs(v)<=sy/2)
                elif gtype in ('sphere','cylinder'):
                    rad=float(geom.findtext('radius'))
                    if gtype=='sphere':
                        # 3-D cross-section of sphere across mower's collision height slab.
                        dz=max(zlo-cz,0,cz-zhi)
                        if dz>rad: continue
                        rad=math.sqrt(max(0,rad*rad-dz*dz))
                    else:
                        length=float(geom.findtext('length'))
                        if cz+length/2<zlo or cz-length/2>zhi: continue
                    mask=(X-cx)**2+(Y-cy)**2<=rad**2
                else:
                    raise ValueError(f'Unsupported SDF collision geometry <{gtype}> in {name}; please convert collision mesh first')
                raw|=mask
                labels.append(name+':'+col.get('name',''))
    padding=footprint_radius+extra_margin
    # Pad outside boundary as obstacle and run Euclidean distance transform.
    pad=int(math.ceil((padding+.5)/resolution))+3
    canvas=np.pad(raw,pad,mode='constant',constant_values=True)
    dist=distance_transform_edt(~canvas)*resolution
    dist=dist[pad:pad+rows,pad:pad+cols]
    # Account for boundary collision even if no fence model.
    boundary=np.minimum.reduce([X-xmin,xmax-X,Y-ymin,ymax-Y])
    clearance=np.minimum(dist,boundary)
    blocked=clearance<=padding
    return Grid(blocked,raw,(xmin,ymin),resolution,clearance,labels)
