import sys
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from mower_manual_mapping_v2.safety import sector_min, max_safe_speed, translation_limit, rotation_allowed
from mower_manual_mapping_v2.core import strict_progress, save_occupancy_map, write_roi, read_roi


def scan(values, amin=-3.141592653589793):
    return SimpleNamespace(ranges=values, angle_min=amin,
                           angle_increment=2*3.141592653589793/len(values),
                           range_min=.15, range_max=10.)


def grid():
    q=SimpleNamespace(x=0,y=0,z=0,w=1)
    info=SimpleNamespace(width=5,height=5,resolution=.1,
                         origin=SimpleNamespace(position=SimpleNamespace(x=0,y=0),orientation=q))
    return SimpleNamespace(info=info,data=[0]*25)


def test_inf_lidar_is_free_space():
    s=scan([float('inf')]*360)
    assert sector_min(s,0,.5) == 10.
    cap,why,nearest=translation_limit(s,True,2.2)
    assert cap == 2.2
    assert rotation_allowed(s)[0]


def test_nan_lidar_fails_closed():
    s=scan([float('nan')]*360)
    assert sector_min(s,0,.5) is None
    assert translation_limit(s,True,2.2)[0] == 0
    assert not rotation_allowed(s)[0]


def test_close_obstacle_stops():
    s=scan([float('inf')]*360)
    s.ranges[180]=.30
    assert translation_limit(s,True,2.0)[0] == 0


def test_braking_speed_decreases_near_wall():
    assert max_safe_speed(1.0)<max_safe_speed(5.0)
    assert max_safe_speed(.3)==0


def test_roi_unknown_not_100_and_inside_only():
    m=grid()
    polygons=[[[.05,.05],[.35,.05],[.35,.35],[.05,.35]]]
    m.data[2+5*2]=-1
    p=strict_progress(m,polygons)
    assert p['unknown_cells']>0 and not p['complete'] and p['progress_percent']<100
    m.data[2+5*2]=0
    p=strict_progress(m,polygons)
    assert p['complete'] and p['progress_percent']==100


def test_roi_outside_rejected():
    m=grid()
    p=strict_progress(m,[[[0,0],[.7,0],[.7,.5],[0,.5]]])
    assert not p['complete'] and p['roi_outside_map']


def test_save_image_yaml(tmp_path):
    m=grid()
    pgm,yaml=save_occupancy_map(m,tmp_path/'manual_latest')
    assert Path(pgm).read_bytes().startswith(b'P5')
    assert 'manual_latest.pgm' in Path(yaml).read_text()


def test_roi_roundtrip(tmp_path):
    poly=[[[0.,0.],[1.,0.],[1.,1.]]]
    out=tmp_path/'roi.json'
    write_roi(out,poly)
    assert read_roi(out)==poly
