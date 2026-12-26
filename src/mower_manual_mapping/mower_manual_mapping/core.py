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


def strict_progress(msg, polygons):
    """100% iff ALL raster cells within configured ROI are known and ROI is fully in map."""
    grid = occupancy_matrix(msg)
    mask, outside, n_poly = roi_mask(msg, polygons)
    total = int(np.count_nonzero(mask))
    unknown = int(np.count_nonzero(mask & (grid == -1)))
    known = total - unknown
    res = float(msg.info.resolution)
    # Avoid even formatting 100.00 for non-zero unknown due to rounding.
    pct = 100.0 * known / total if total else 0.0
    return {
        'roi_ready': bool(n_poly and total and not outside),
        'roi_outside_map': outside,
        'polygon_count': n_poly,
        'roi_cells': total,
        'known_cells': known,
        'unknown_cells': unknown,
        'known_m2': round(known * res * res, 3),
        'unknown_m2': round(unknown * res * res, 3),
        'roi_area_m2': round(total * res * res, 3),
        'progress_percent': pct,
        'complete': bool(n_poly and total and unknown == 0 and not outside),
    }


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
