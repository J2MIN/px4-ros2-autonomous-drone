"""Visual servo controller. All angles are degrees; image error is normalized."""
import math
from dataclasses import dataclass

@dataclass
class Servo:
    yaw_origin: float
    pitch_origin: float
    yaw_sign: float = 1.0
    pitch_sign: float = -1.0
    gain: float = 0.3
    deadband: float = 0.08
    max_step: float = 1.0
    yaw_span: float = 40.0
    pitch_span: float = 20.0

    def target(self, yaw, pitch, ex, ey, fx_ratio, fy_ratio):
        def delta(error, focal, sign):
            if abs(error) < self.deadband:
                return 0.0
            angle = math.degrees(math.atan(error / (2 * focal)))
            return max(-self.max_step, min(self.max_step, sign * self.gain * angle))
        dy = delta(ex, fx_ratio, self.yaw_sign)
        dp = delta(ey, fy_ratio, self.pitch_sign)
        y = max(self.yaw_origin-self.yaw_span, min(self.yaw_origin+self.yaw_span, yaw+dy))
        p = max(max(-25.0,self.pitch_origin-self.pitch_span), min(min(45.0,self.pitch_origin+self.pitch_span),pitch+dp))
        return y, p
