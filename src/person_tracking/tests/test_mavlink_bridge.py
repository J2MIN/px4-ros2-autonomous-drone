"""MAVLink 짐벌 브리지의 각도 계산 테스트 (하드웨어·ROS 없이 실행)"""
import math
import unittest

from rs4_person_tracker.mavlink_bridge import (RateLimiter, device_setpoint, euler_deg_to_quat, move_duration,
                                               quat_to_euler_deg, wrap180)

EARTH, RETRACT, NEUTRAL = 64, 1, 2  # GIMBAL_DEVICE_FLAGS 값 (YAW_IN_EARTH_FRAME, RETRACT, NEUTRAL)


class MathTests(unittest.TestCase):
    def test_quaternion_round_trip(self):
        for roll, pitch, yaw in [(0, 0, 0), (0, 10, 0), (0, -30, 45), (0, 20, -170), (5, -60, 90)]:
            r, p, y = quat_to_euler_deg(euler_deg_to_quat(roll, pitch, yaw))
            self.assertAlmostEqual(r, roll, places=6)
            self.assertAlmostEqual(p, pitch, places=6)
            self.assertAlmostEqual(wrap180(y - yaw), 0, places=6)

    def test_wrap180(self):
        self.assertAlmostEqual(wrap180(190), -170)
        self.assertAlmostEqual(wrap180(-190), 170)
        self.assertAlmostEqual(wrap180(10), 10)


class SetpointTests(unittest.TestCase):
    def sp(self, q, flags=0, vyaw=None):
        return device_setpoint(q, flags, vyaw, EARTH, RETRACT, NEUTRAL)

    def test_vehicle_frame(self):
        yaw, pitch = self.sp(euler_deg_to_quat(0, -15, 25))
        self.assertAlmostEqual(yaw, 25, places=6)
        self.assertAlmostEqual(pitch, -15, places=6)

    def test_earth_frame_subtracts_vehicle_heading(self):
        # 지구 기준 yaw 100도, 기체 heading 90도 → 기체 기준 10도
        yaw, _ = self.sp(euler_deg_to_quat(0, 0, 100), EARTH, vyaw=90)
        self.assertAlmostEqual(yaw, 10, places=6)
        # 180도 경계를 넘어도 -180~180로 정리
        yaw, _ = self.sp(euler_deg_to_quat(0, 0, -170), EARTH, vyaw=170)
        self.assertAlmostEqual(yaw, 20, places=6)

    def test_earth_frame_without_heading_is_ignored(self):
        self.assertIsNone(self.sp(euler_deg_to_quat(0, 0, 100), EARTH, vyaw=None))

    def test_nan_quaternion_is_ignored(self):
        self.assertIsNone(self.sp([math.nan] * 4))

    def test_retract_and_neutral(self):
        self.assertEqual(self.sp(euler_deg_to_quat(0, 30, 30), RETRACT), 'neutral')
        self.assertEqual(self.sp([math.nan] * 4, NEUTRAL), 'neutral')


class TimingTests(unittest.TestCase):
    def test_move_duration_bounds(self):
        self.assertEqual(move_duration(1, 45, .2, 2), .2)       # 작은 스텝은 최소 시간
        self.assertAlmostEqual(move_duration(45, 45, .2, 2), 1)  # 45도/초
        self.assertEqual(move_duration(180, 45, .2, 2), 2)      # 최대 시간 제한

    def test_rate_limiter_keeps_latest_only(self):
        rl = RateLimiter(0.05)
        rl.put(1)
        rl.put(2)
        self.assertEqual(rl.take(1.0), 2)      # 최신 값만
        rl.put(3)
        self.assertIsNone(rl.take(1.01))       # 주기 전에는 대기
        self.assertEqual(rl.take(1.06), 3)
        self.assertIsNone(rl.take(2.0))        # 새 값 없음


if __name__ == '__main__':
    unittest.main()
