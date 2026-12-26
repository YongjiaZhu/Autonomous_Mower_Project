import math
from pathlib import Path
from types import SimpleNamespace as Obj
import numpy as np
import yaml
from PIL import Image

from mower_manual_mapping.core import (
    strict_progress, grid_to_world, world_to_grid, save_occupancy_map,
    read_roi, write_roi, color_map)
from mower_manual_mapping.safety import stop_distance, allowed_translation


def fake_map(grid, res=1, theta=0):
    grid = np.asarray(grid, dtype=np.int16)
    x, y = 2.0, -4.0
    quat = Obj(x=0.0, y=0.0, z=math.sin(theta/2), w=math.cos(theta/2))
    return Obj(info=Obj(width=grid.shape[1], height=grid.shape[0], resolution=res,
                        origin=Obj(position=Obj(x=x, y=y, z=0), orientation=quat)),
               data=grid.flatten().tolist())


def full_roi(msg):
    h, w = msg.info.height, msg.info.width
    # Draw inside grid at pixel centers and fill all cells exactly when mask rasterized.
    corners = [(0.0,0.0), (w-.01,0.0), (w-.01,h-.01), (0.0,h-.01)]
    return [[list(grid_to_world(msg, *p)) for p in corners]]


def test_known_unknown_and_100():
    msg = fake_map([[0,0,0,0],[0,-1,100,0],[0,0,0,0],[0,0,0,0]])
    p = full_roi(msg)
    stat = strict_progress(msg, p)
    assert stat['roi_ready'] and stat['unknown_cells'] == 1
    assert stat['complete'] is False and stat['progress_percent'] < 100
    msg.data[5] = 0
    stat = strict_progress(msg, p)
    assert stat['complete'] and stat['unknown_cells'] == 0 and stat['progress_percent'] == 100


def test_roi_outside_map_never_complete():
    msg = fake_map(np.zeros((10,10), dtype=np.int16))
    poly = [list(grid_to_world(msg, *a)) for a in ((1,1),(11,1),(11,9),(1,9))]
    stats = strict_progress(msg, [poly])
    assert stats['roi_outside_map']
    assert not stats['complete']


def test_rotated_coordinate_roundtrip():
    msg = fake_map(np.zeros((10,10)), theta=0.7)
    for gx, gy in ((1,2), (8.5,5.5)):
        x,y = grid_to_world(msg, gx, gy)
        nx,ny = world_to_grid(msg, x,y)
        assert abs(nx-gx)<1e-9 and abs(ny-gy)<1e-9


def test_export_and_roi(tmp_path):
    msg = fake_map([[0,-1,100],[30,50,75]], .05)
    p, y = save_occupancy_map(msg, tmp_path / 'manual_latest')
    conf = yaml.safe_load(Path(y).read_text())
    assert conf['image']=='manual_latest.pgm'
    im = np.asarray(Image.open(p))
    assert im[0,0] > im[0,2]
    assert im[1,0] == 254 and im[1,1] == 205 and im[1,2] == 0
    polygons = [[list(grid_to_world(msg, *q)) for q in ((0,0),(2,0),(2,1))]]
    write_roi(tmp_path/'roi.json', polygons)
    assert read_roi(tmp_path/'roi.json') == polygons


def test_stop_distance_increases():
    assert stop_distance(5) > 10
    assert stop_distance(.2) < stop_distance(2)
