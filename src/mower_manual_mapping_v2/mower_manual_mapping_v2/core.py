"""Map export and strict, operator-defined ROI statistics (ROS independent)."""
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image, ImageDraw
import yaml


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def occupancy_matrix(msg):
    width, height = int(msg.info.width), int(msg.info.height)
    if width <= 0 or height <= 0 or len(msg.data) != width * height:
        raise ValueError('OccupancyGrid size mismatch')
    return np.asarray(msg.data, dtype=np.int16).reshape(height, width)


def world_to_grid(msg, x, y):
    origin = msg.info.origin.position
    theta = yaw_from_quaternion(msg.info.origin.orientation)
    dx, dy = x - origin.x, y - origin.y
    res = float(msg.info.resolution)
    if res <= 0:
        raise ValueError('Map resolution must be positive')
    return ((math.cos(theta)*dx + math.sin(theta)*dy)/res,
            (-math.sin(theta)*dx + math.cos(theta)*dy)/res)


def grid_to_world(msg, gx, gy):
    origin = msg.info.origin.position
    theta = yaw_from_quaternion(msg.info.origin.orientation)
    res = float(msg.info.resolution)
    return (origin.x + res * (math.cos(theta)*gx - math.sin(theta)*gy),
            origin.y + res * (math.sin(theta)*gx + math.cos(theta)*gy))


def roi_mask(msg, polygons):
    """Union of polygons. Mark ROI invalid if any vertex is beyond current map."""
    w, h = int(msg.info.width), int(msg.info.height)
    image = Image.new('1', (w, h), 0)
    drawer = ImageDraw.Draw(image)
    outside = False
    valid_polygons = 0
    for polygon in polygons:
        if len(polygon) < 3:
            continue
        points = []
        for x, y in polygon:
            gx, gy = world_to_grid(msg, float(x), float(y))
            if gx < 0 or gx > w or gy < 0 or gy > h:
                outside = True
            points.append((gx, (h - 1) - gy))
        drawer.polygon(points, fill=1)
        valid_polygons += 1
    return np.asarray(image, dtype=bool), outside, valid_polygons


def auto_garden_polygon(start_map_xy_yaw, spawn_world=(0.0, 0.0),
                        bounds=(-11.85, 11.85, -9.85, 9.85)):
    """Fixed garden ROI in 'map' coordinates, anchored at the known Gazebo spawn.

    On the first SLAM map TF, the robot map pose may be (0,0) even though the
    Gazebo/world physical spawn is (0,-5.8). Transform known world dimensions
    relative to that spawn; never conflate Gazebo world with SLAM map frame.
    """
    mx, my, yaw = [float(v) for v in start_map_xy_yaw]
    wx, wy = [float(v) for v in spawn_world]
    xmin, xmax, ymin, ymax = [float(v) for v in bounds]
    if not xmin < xmax or not ymin < ymax:
        raise ValueError('Invalid known garden bounds')
    cy, sy = math.cos(yaw), math.sin(yaw)
    corners = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
    return [[mx + cy*(x-wx)-sy*(y-wy), my+sy*(x-wx)+cy*(y-wy)] for x,y in corners]


def strict_progress(msg, polygons):
    """Count all ROI cells including cells *outside* current /map extent.

    Otherwise a small starting map falsely reads as near 100%, with large
    not-yet-allocated world areas excluded from the denominator.
    """
    grid = occupancy_matrix(msg)
    w, h = grid.shape[1], grid.shape[0]
    all_pts = []
    converted = []
    for polygon in polygons:
        if len(polygon) < 3: continue
        pts = [world_to_grid(msg,float(x),float(y)) for x,y in polygon]
        all_pts.extend(pts); converted.append(pts)
    if not converted:
        return {'roi_ready': False, 'roi_outside_map': True, 'polygon_count': 0,
                'roi_cells': 0, 'known_cells': 0, 'unknown_cells': 0,
                'known_m2':0., 'unknown_m2':0., 'roi_area_m2':0.,
                'progress_percent':0., 'complete':False}
    minx = math.floor(min(p[0] for p in all_pts))-2
    miny = math.floor(min(p[1] for p in all_pts))-2
    maxx = math.ceil(max(p[0] for p in all_pts))+2
    maxy = math.ceil(max(p[1] for p in all_pts))+2
    roi_width,roi_height = maxx-minx+1,maxy-miny+1
    if roi_width*roi_height>4_000_000:
        raise ValueError('Auto ROI unexpectedly too large: check world/map frame alignment')
    canvas = Image.new('1',(roi_width,roi_height),0)
    draw = ImageDraw.Draw(canvas)
    for pts in converted:
        draw.polygon([(gx-minx,gy-miny) for gx,gy in pts],fill=1)
    mask = np.asarray(canvas,dtype=bool)
    total = int(mask.sum())
    # Map cells outside current raster are unknown by definition.
    ix0,ix1=max(0,minx),min(w,maxx+1)
    iy0,iy1=max(0,miny),min(h,maxy+1)
    known = 0
    if ix1>ix0 and iy1>iy0:
        overlap_mask=mask[iy0-miny:iy1-miny,ix0-minx:ix1-minx]
        known = int(np.count_nonzero(overlap_mask & (grid[iy0:iy1,ix0:ix1]>=0)))
    unknown = total-known
    outside = bool(any(gx<0 or gy<0 or gx>w-1 or gy>h-1 for gx,gy in all_pts))
    res = float(msg.info.resolution)
    return {'roi_ready':bool(total), 'roi_outside_map':outside,
            'polygon_count':len(converted), 'roi_cells':total,
            'known_cells':known,'unknown_cells':unknown,
            'known_m2':round(known*res*res,3),
            'unknown_m2':round(unknown*res*res,3),
            'roi_area_m2':round(total*res*res,3),
            'progress_percent':100.0*known/total if total else 0.,
            'complete':bool(total and unknown==0 and not outside)}

def color_map(msg):
    grid = occupancy_matrix(msg)
    gray = np.full(grid.shape, 205, dtype=np.uint8)
    is_known = grid >= 0
    # Standard occupancy greyscale, 0=free, 100=occupied.
    gray[is_known] = np.clip(np.rint((100 - grid[is_known])*254/100), 0, 254).astype(np.uint8)
    return np.flipud(gray)   # .pgm pixels are top-down, ROS map row 0 is bottom.


def atomic_bytes(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix='.' + path.name + '.', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, str(path))
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def save_occupancy_map(msg, base):
    base = Path(base)
    raster = color_map(msg)
    height, width = raster.shape
    pgm = base.with_suffix('.pgm')
    yaml_path = base.with_suffix('.yaml')
    content = f'P5\n# ROS2 manual mapping\n{width} {height}\n255\n'.encode('ascii') + raster.tobytes()
    atomic_bytes(pgm, content)
    pose = msg.info.origin
    cfg = {'image': pgm.name, 'mode': 'trinary',
           'resolution': float(msg.info.resolution),
           'origin': [float(pose.position.x), float(pose.position.y),
                      yaw_from_quaternion(pose.orientation)],
           'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}
    atomic_bytes(yaml_path, yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False).encode('utf-8'))
    return str(pgm), str(yaml_path)


def read_roi(path):
    path = Path(path)
    if not path.is_file():
        return []
    with path.open('r', encoding='utf-8') as f:
        obj = json.load(f)
    if obj.get('frame_id') != 'map':
        raise ValueError('ROI must use map frame')
    polygons = obj.get('polygons', [])
    if not isinstance(polygons, list):
        raise ValueError('ROI polygons must be a list')
    for poly in polygons:
        if len(poly) < 3 or any(len(p) != 2 for p in poly):
            raise ValueError('ROI polygon must have at least 3 [x,y] points')
    return polygons


def write_roi(path, polygons):
    if not polygons or any(len(p) < 3 for p in polygons):
        raise ValueError('ROI requires one or more polygons of at least 3 vertices')
    atom = {'frame_id': 'map', 'polygons': polygons,
            'metric': 'all cells in ROI known; obstacles included; -1 counted unknown'}
    atomic_bytes(path, json.dumps(atom, ensure_ascii=False, indent=2).encode('utf-8'))
