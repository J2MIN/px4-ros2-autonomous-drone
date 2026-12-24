"""Filtered visual velocity servo, streamed as finite overlapping position moves."""
import math
import time
from dataclasses import dataclass, field

@dataclass
class Servo:
    yaw_origin: float
    pitch_origin: float
    yaw_sign: float = 1.0
    pitch_sign: float = -1.0
    gain: float = 1.8  # angular error -> deg/s
    deadband: float = .035  # stop threshold, fraction of half-frame
    max_step: float = 6.0
    yaw_span: float = 60.0
    pitch_span: float = 25.0
    resume_band: float = .075
    max_speed: float = 40.0
    acceleration: float = 80.0
    filter_tau: float = .10
    horizon: float = .20
    pitch_lo: float = None  # 노드가 지정한 pitch 하한 (-inf = 제한 없음)
    pitch_hi: float = None  # 노드가 지정한 pitch 상한 (+inf = 제한 없음)
    _last: float = field(default=None,init=False)
    _error: list = field(default_factory=lambda:[0.,0.],init=False)
    _velocity: list = field(default_factory=lambda:[0.,0.],init=False)
    _active: list = field(default_factory=lambda:[False,False],init=False)

    def reset(self):
        self._last=None;self._error=[0.,0.];self._velocity=[0.,0.];self._active=[False,False]

    def target(self,yaw,pitch,ex,ey,fx_ratio,fy_ratio,now=None):
        now=time.monotonic() if now is None else now
        dt=.05 if self._last is None else max(.001,min(.10,now-self._last))
        self._last=now
        alpha=1-math.exp(-dt/self.filter_tau)
        offsets=[]
        for axis,(raw,focal,sign) in enumerate(((ex,fx_ratio,self.yaw_sign),(ey,fy_ratio,self.pitch_sign))):
            self._error[axis]+=alpha*(raw-self._error[axis])
            error=self._error[axis]
            if self._active[axis]:
                if abs(error)<=self.deadband or abs(raw)<=self.deadband:
                    self._active[axis]=False
                    self._error[axis]=raw
            elif abs(error)>=self.resume_band:
                self._active[axis]=True
            if not self._active[axis]:
                # Hold current pose. The finite position trajectory decelerates the motor.
                self._velocity[axis]=0.;offsets.append(0.);continue
            angle=math.degrees(math.atan(abs(error)/(2*focal)))-math.degrees(math.atan(self.deadband/(2*focal)))
            requested=sign*math.copysign(self.max_speed*math.tanh(self.gain*max(0.,angle)/self.max_speed),error)
            velocity=self._velocity[axis]
            # Slow through zero before reversing, rather than snapping between directions.
            if requested*velocity<0:requested=0.
            velocity+=max(-self.acceleration*dt,min(self.acceleration*dt,requested-velocity))
            self._velocity[axis]=velocity
            offsets.append(max(-self.max_step,min(self.max_step,velocity*self.horizon)))
        y=max(self.yaw_origin-self.yaw_span,min(self.yaw_origin+self.yaw_span,yaw+offsets[0]))
        lo=self.pitch_lo if self.pitch_lo is not None else max(-25.,self.pitch_origin-self.pitch_span)
        hi=self.pitch_hi if self.pitch_hi is not None else min(45.,self.pitch_origin+self.pitch_span)
        p=max(lo,min(hi,pitch+offsets[1]))
        return y,p
