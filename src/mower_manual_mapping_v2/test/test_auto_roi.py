import math
from test_logic import grid
from mower_manual_mapping_v2.core import auto_garden_polygon, strict_progress


def test_auto_garden_mapping_frame_alignment():
    r = auto_garden_polygon((0,0,0), (0,0),(-10,10,-9,9))
    assert all(abs(c-e)<1e-8 for point, expected in zip(r,[(-10,-9),(10,-9),(10,9),(-10,9)]) for c,e in zip(point,expected))


def test_auto_garden_not_false_100_when_map_smaller():
    msg=grid()
    region=[[[0,0],[.8,0],[.8,.8],[0,.8]]]
    p=strict_progress(msg,region)
    assert p['roi_ready']
    assert p['roi_outside_map']
    assert p['unknown_cells'] > 0
    assert p['progress_percent'] < 100.
    assert not p['complete']


def test_unknown_1_cell_never_100():
    msg=grid()
    msg.data[2+5*2]=-1
    p=strict_progress(msg,[[[0,0],[.4,0],[.4,.4],[0,.4]]])
    assert p['unknown_cells']==1
    assert p['progress_percent']<100. and not p['complete']
