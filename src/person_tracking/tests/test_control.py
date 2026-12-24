import math
import unittest
from rs4_person_tracker.control import Servo

class ServoTests(unittest.TestCase):
    def test_center_noise_never_starts(self):
        s=Servo(0,0)
        for i in range(100):self.assertEqual(s.target(0,0,(-1)**i*.05,0,.8,1.1,now=i*.05),(0,0))
    def test_speed_grows_with_distance(self):
        speeds=[]
        for error in [.10,.3,.8]:
            s=Servo(0,0)
            for i in range(40):s.target(0,0,error,0,.8,1.1,now=i*.05)
            speeds.append(s._velocity[0])
        self.assertLess(speeds[0],speeds[1]);self.assertLess(speeds[1],speeds[2]);self.assertLess(speeds[2],40)
    def test_acceleration_bound(self):
        s=Servo(0,0);previous=0
        for i in range(30):
            s.target(0,0,1,0,.8,1.1,now=i*.05)
            self.assertLessEqual(abs(s._velocity[0]-previous),4.000001);previous=s._velocity[0]
    def test_stop_then_hysteresis_holds(self):
        s=Servo(0,0)
        for i in range(30):s.target(0,0,.4,0,.8,1.1,now=i*.05)
        self.assertEqual(s.target(3,0,0,0,.8,1.1,now=1.5),(3,0))
        for i in range(30):
            self.assertEqual(s.target(3,0,(-1)**i*.05,0,.8,1.1,now=1.55+i*.05),(3,0))
    def test_direction_reversal_brakes_first(self):
        s=Servo(0,0)
        for i in range(20):s.target(0,0,.5,0,.8,1.1,now=i*.05)
        previous=s._velocity[0]
        for i in range(30):
            s.target(0,0,-.5,0,.8,1.1,now=1+i*.05)
            self.assertFalse(previous*s._velocity[0]<0);previous=s._velocity[0]
    def test_bounds_and_inverse_mount(self):
        s=Servo(0,0,yaw_sign=-1,pitch_sign=1)
        for i in range(40):y,p=s.target(-59,24,1,1,.8,1.1,now=i*.05)
        self.assertEqual((y,p),(-60,25))
    def test_responsive_profile_converges_with_latency(self):
        s=Servo(0,0,gain=2.8,max_step=12,resume_band=.06,max_speed=60,acceleration=160,filter_tau=.05)
        yaw=0.;history=[.65]*3;positions=[]
        target_angle=math.degrees(math.atan(.65/1.6))
        for i in range(200):
            error=math.tan(math.radians(target_angle-yaw))*1.6;history.append(error)
            y,_=s.target(yaw,0,history.pop(0),0,.8,1.1,now=i*.05)
            yaw+=(y-yaw)*.05/.2;positions.append(yaw)
        self.assertLess(abs(error),.06)
        self.assertLess(max(positions[-40:])-min(positions[-40:]),.05)
    def test_reset_clears_motion(self):
        s=Servo(0,0);s.target(0,0,1,0,.8,1.1,now=0);s.reset()
        self.assertEqual(s._velocity,[0,0]);self.assertEqual(s._active,[False,False])
    def test_delayed_plant_converges_without_center_oscillation(self):
        s=Servo(0,0);yaw=0.;history=[.65]*3;positions=[]
        target_angle=math.degrees(math.atan(.65/1.6))
        for i in range(240):
            error=math.tan(math.radians(target_angle-yaw))*1.6;history.append(error)
            y,_=s.target(yaw,0,history.pop(0),0,.8,1.1,now=i*.05)
            yaw+=(y-yaw)*.05/.2;positions.append(yaw)
        self.assertLess(abs(error),.075)
        self.assertLess(max(positions[-40:])-min(positions[-40:]),.05)

if __name__=='__main__':unittest.main()
