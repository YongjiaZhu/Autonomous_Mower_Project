"""Pure Python unit tests, no ROS/Gazebo needed."""
import math
import unittest
from tracking import SmoothPursuit, PoseAlignment, interpolate, projection, wrap

class TrackingTest(unittest.TestCase):
    def test_projection(self):
        s,d=projection([(0,0),(3,0),(3,4)],(2,1))
        self.assertAlmostEqual(s,2)
        self.assertAlmostEqual(d,1)
    def test_interpolate(self):
        self.assertEqual(interpolate([(0,0),(3,0),(3,4)],5),(3.,2.))
    def test_angle(self):
        self.assertAlmostEqual(wrap(3*math.pi),math.pi)
    def test_alignment(self):
        a=PoseAlignment((3,4,math.pi/2),(9,8,0))
        x,y,yaw=a.to_world(3,5,math.pi/2)
        self.assertAlmostEqual(x,10);self.assertAlmostEqual(y,8)
        self.assertAlmostEqual(yaw,0)
        ox,oy=a.to_odom(x,y)
        self.assertAlmostEqual(ox,3);self.assertAlmostEqual(oy,5)
    def test_smooth_control(self):
        controller=SmoothPursuit([(0,0),(3,0)],speed=1.5)
        c=controller.compute(0,0,0,.1)
        self.assertLessEqual(c.linear,.041)
        self.assertAlmostEqual(c.angular,0)
    def test_heading_turn(self):
        controller=SmoothPursuit([(0,0),(0,3)],speed=.4)
        c=controller.compute(0,0,0,.1)
        self.assertEqual(c.linear,0)
        self.assertGreater(c.angular,0)
    def test_arrival(self):
        c=SmoothPursuit([(0,0),(1,0)],speed=.5).compute(.95,0,0,.1)
        self.assertTrue(c.done)
        self.assertEqual(c.linear,0)
    def test_unicycle_tracking(self):
        pts=[(0,0),(3,0),(3,2)]
        control=SmoothPursuit(pts,speed=.35,lookahead=.5,goal_tolerance=.3)
        x=y=yaw=0.
        for _ in range(2000):
            cmd=control.compute(x,y,yaw,.05)
            if cmd.done:break
            x+=cmd.linear*math.cos(yaw)*.05
            y+=cmd.linear*math.sin(yaw)*.05
            yaw=wrap(yaw+cmd.angular*.05)
        self.assertLess(math.dist((x,y),pts[-1]),.35)

if __name__=='__main__':unittest.main()
