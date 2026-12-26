import math
from mower_manual_mapping_v2.motion import SmoothDrive, MotionProfile, slew

def test_forward_ramps_above_one_meter_second():
    s=SmoothDrive();p=MotionProfile();trace=[]
    for i in range(40):
        v,w=s.step(1,0,2.2,.05,p);trace.append(v)
    assert trace[0]>0 and max(trace)>2.0 and abs(trace[-1]-2.2)<1e-5
    assert all(trace[i]>=trace[i-1] for i in range(1,len(trace)))

def test_release_smooth_brake_and_emergency_stop():
    s=SmoothDrive();p=MotionProfile()
    for i in range(20):s.step(1,0,2,.05,p)
    old=s.linear; v,_=s.step(0,0,2,.05,p)
    assert 0<v<old
    s.emergency_stop();assert (s.linear,s.angular)==(0,0)

def test_smooth_turn_and_lateral_limit():
    s=SmoothDrive();p=MotionProfile();prev=0
    for _ in range(30):
        v,w=s.step(1,1,2.2,.05,p)
        assert abs(w-prev)<=p.angular_accel*.05+1e-9 or abs(w-prev)<=p.angular_decel*.05+1e-9
        prev=w
    assert v>2
    assert abs(w) <= p.lateral_accel/v + 1e-7

def test_reverse_and_change_direction():
    s=SmoothDrive();p=MotionProfile()
    for _ in range(20):s.step(1,0,2.2,.05,p)
    values=[]
    for _ in range(60):values.append(s.step(-1,0,2.2,.05,p)[0])
    assert values[0]>=0 and values[-1]<-1.0 and min(values)>=-p.max_reverse

def test_turn_in_place_no_forward_motion():
    s=SmoothDrive();p=MotionProfile()
    for _ in range(20):v,w=s.step(0,1,1.2,.05,p)
    assert v==0 and 0<w<=p.max_turn

def test_slew_reaches_zero_not_overshoot():
    assert slew(.1,0,2,4,.1)==0
    assert slew(-.1,0,2,4,.1)==0
