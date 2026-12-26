"""Atomic PGM/YAML occupancy grid export for nav2_map_server.

Pure Python / NumPy: no requirement to run a separate map saver lifecycle node.
Map orientation follows the ROS map_server convention (top row is +y).
"""
import math
import os
from pathlib import Path
import numpy as np


def save_map(map_msg, prefix):
    """Save nav2-compatible trinary occupancy map. Return (pgm, yaml).

    free cells (0..19) -> 254, occupied (65..100) -> 0, other -> 205.
    YAML is replaced last to indicate a matching image is available.
    """
    info = map_msg.info
    w, h = int(info.width), int(info.height)
    if w < 1 or h < 1 or len(map_msg.data) != w*h:
        raise ValueError('No valid occupancy grid available')
    arr = np.asarray(map_msg.data, dtype=np.int16).reshape((h, w))
    pix = np.full((h, w), 205, dtype=np.uint8)
    pix[(arr >= 0) & (arr <= 19)] = 254
    pix[arr >= 65] = 0
    # First PGM scanline corresponds to the highest world y.
    image = np.flipud(pix)
    prefix = Path(os.path.expanduser(str(prefix))).resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    pgm = prefix.with_suffix('.pgm')
    yaml = prefix.with_suffix('.yaml')
    tmp_image = str(pgm) + '.tmp'
    tmp_yaml = str(yaml) + '.tmp'
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    with open(tmp_image, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode('ascii'))
        f.write(image.tobytes())
    os.replace(tmp_image, pgm)
    metadata = (
        f'image: {pgm.name}\n'
        'mode: trinary\n'
        f'resolution: {float(info.resolution):.9f}\n'
        f'origin: [{info.origin.position.x:.9f}, '
        f'{info.origin.position.y:.9f}, {yaw:.9f}]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n'
    )
    with open(tmp_yaml, 'w', encoding='utf-8') as f:
        f.write(metadata)
    os.replace(tmp_yaml, yaml)
    return str(pgm), str(yaml)


def known_metrics(map_msg, roi=(-12.0, 12.0, -4.2, 15.8)):
    """Known map area and approximate coverage of a configured map-frame ROI.

    ROI assumes map origin approximately matches mower's initial odom (0,0).
    This is an *indicative surveyed area*, NOT proof of full navigable coverage.
    """
    info = map_msg.info
    w, h = int(info.width), int(info.height)
    if w < 1 or h < 1 or len(map_msg.data) != w*h:
        return dict(known_m2=0.0, roi_known_m2=0.0, roi_percent=0.0)
    known = np.asarray(map_msg.data, dtype=np.int16).reshape((h, w)) != -1
    res = float(info.resolution)
    known_m2 = int(np.count_nonzero(known)) * res*res
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    x0, x1, y0, y1 = roi
    xs = (np.arange(w) + .5)*res
    ys = (np.arange(h) + .5)*res
    c, s = math.cos(yaw), math.sin(yaw)
    wx = info.origin.position.x + c*xs[None,:] - s*ys[:,None]
    wy = info.origin.position.y + s*xs[None,:] + c*ys[:,None]
    in_roi = (wx >= x0) & (wx <= x1) & (wy >= y0) & (wy <= y1)
    roi_known_m2 = int(np.count_nonzero(known & in_roi))*res*res
    denom = max(1e-6, (x1-x0)*(y1-y0))
    return dict(known_m2=round(known_m2, 2),
                roi_known_m2=round(roi_known_m2, 2),
                roi_percent=round(100*min(1.0,roi_known_m2/denom), 1))
