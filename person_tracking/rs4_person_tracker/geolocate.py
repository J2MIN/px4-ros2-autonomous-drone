"""영상 속 차량의 지면 좌표 계산 (ROS 없이 시험 가능한 순수 함수)

좌표계: NED(북, 동, 아래), 단위 m·도. yaw는 북쪽에서 시계 방향 +, pitch는 위 +.
카메라 방향 = 드론 heading + 짐벌 관절각 yaw, 하향각·roll = 짐벌 자세각(중력 기준).
"""
import bisect
import math
from collections import deque

import numpy as np

EARTH_R = 6371000.0  # PX4 lib/geo와 같은 값


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def rotation(yaw, pitch, roll):
    """카메라 몸체(앞, 오른쪽, 아래) → NED 회전행렬"""
    y, p, r = (math.radians(a) for a in (yaw, pitch, roll))
    cy, sy, cp, sp, cr, sr = math.cos(y), math.sin(y), math.cos(p), math.sin(p), math.cos(r), math.sin(r)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


class Camera:
    """핀홀 + plumb_bob 왜곡. rotate180: 추적기가 영상을 180도 돌려 검출한 경우"""

    def __init__(self, k, d, width, height, rotate180=False):
        self.fx, self.cx, self.fy, self.cy = k[0], k[2], k[4], k[5]
        self.d = (list(d) + [0.0] * 5)[:5]
        self.w, self.h, self.rot = width, height, rotate180

    def _distort(self, x, y):
        k1, k2, p1, p2, k3 = self.d
        r2 = x*x + y*y
        g = 1 + r2*(k1 + r2*(k2 + r2*k3))
        return x*g + 2*p1*x*y + p2*(r2 + 2*x*x), y*g + p1*(r2 + 2*y*y) + 2*p2*x*y

    def ray(self, u, v):
        """검출 영상의 픽셀 → (앞, 오른쪽, 아래) 방향"""
        if self.rot:
            u, v = self.w - 1 - u, self.h - 1 - v
        xd, yd = (u - self.cx) / self.fx, (v - self.cy) / self.fy
        x, y = xd, yd
        for _ in range(12):
            dx, dy = self._distort(x, y)
            x, y = x + xd - dx, y + yd - dy
        if self.rot:
            x, y = -x, -y
        return np.array([1.0, x, y])

    def project(self, body):
        """(앞, 오른쪽, 아래) → 검출 영상 픽셀. 카메라 뒤면 None"""
        if body[0] <= 0.01:
            return None
        x, y = body[1] / body[0], body[2] / body[0]
        if math.hypot(x, y) > 1.25:
            return None  # 화각 밖: 왜곡 다항식이 뒤집혀 화면 안으로 접히는 구간 (D455 모서리는 약 1.07)
        if self.rot:
            x, y = -x, -y
        x, y = self._distort(x, y)
        u, v = x*self.fx + self.cx, y*self.fy + self.cy
        return (self.w - 1 - u, self.h - 1 - v) if self.rot else (u, v)


def locate(camera, u, v, pos, heading, gimbal, ground_z, target_height=0.75, mount=(0.0, 0.0, 0.0), min_depression=25.0):
    """픽셀 → 목표 (북, 동, 하향각). pos=(북,동,아래), gimbal=(관절 yaw, 자세 pitch, 자세 roll).
    계산할 수 없거나 하향각이 작아 믿기 어려우면 None"""
    # mount: 카메라가 짐벌 판 위에서 돌아간 각도(yaw, pitch, roll). 짐벌과 함께 돌므로 오른쪽에 곱함
    r = rotation(heading + gimbal[0], gimbal[1], gimbal[2]) @ rotation(*mount)
    d = r @ camera.ray(u, v)
    depression = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
    height = (ground_z - target_height) - pos[2]
    if depression < min_depression or height < 1.0:
        return None
    s = height / d[2]
    return pos[0] + s*d[0], pos[1] + s*d[1], depression


def to_latlon(n, e, lat0, lon0):
    """EKF 기준점에서 (북, 동) m → 위경도 (PX4 MapProjection::reproject와 같은 식)"""
    x, y = n / EARTH_R, e / EARTH_R
    c = math.hypot(x, y)
    if c < 1e-15:
        return lat0, lon0
    a, o = math.radians(lat0), math.radians(lon0)
    lat = math.asin(math.cos(c)*math.sin(a) + x*math.sin(c)*math.cos(a)/c)
    lon = o + math.atan2(y*math.sin(c), c*math.cos(a)*math.cos(c) - x*math.sin(a)*math.sin(c))
    return math.degrees(lat), math.degrees(lon)


def to_ne(lat, lon, lat0, lon0):
    """위경도 → EKF 기준점에서 (북, 동) m (to_latlon의 반대)"""
    a, b, d = math.radians(lat), math.radians(lat0), math.radians(lon - lon0)
    c = math.acos(max(-1.0, min(1.0, math.sin(b)*math.sin(a) + math.cos(b)*math.cos(a)*math.cos(d))))
    k = c / math.sin(c) if c > 1e-9 else 1.0
    return k*(math.cos(b)*math.sin(a) - math.sin(b)*math.cos(a)*math.cos(d))*EARTH_R, k*math.cos(a)*math.sin(d)*EARTH_R


class History:
    """시각이 붙은 값 보관 + 선형 보간. angles: 360도 경계를 넘는 각도 항목 번호"""

    def __init__(self, angles=(), seconds=3.0, max_gap=0.3):
        self.t, self.v = [], []
        self.angles, self.seconds, self.max_gap = set(angles), seconds, max_gap

    def add(self, t, values):
        if self.t and t <= self.t[-1]:
            if self.t[-1] - t < 1.0:
                return  # 순서가 바뀐 메시지
            self.t, self.v = [], []  # 시계가 뒤로 점프: 처음부터
        self.t.append(t)
        self.v.append(tuple(values))
        k = bisect.bisect_left(self.t, t - self.seconds)
        if k:
            del self.t[:k], self.v[:k]

    def at(self, t):
        i = bisect.bisect_left(self.t, t)
        if i < len(self.t) and self.t[i] == t:
            return self.v[i]
        if i == 0 or i == len(self.t) or self.t[i] - self.t[i-1] > self.max_gap:
            return None  # 범위 밖이거나 앞뒤 간격이 너무 큼
        f = (t - self.t[i-1]) / (self.t[i] - self.t[i-1])
        return tuple(a + f*(wrap180(b - a) if k in self.angles else b - a)
                     for k, (a, b) in enumerate(zip(self.v[i-1], self.v[i])))


class Estimator:
    """한 차량의 좌표 표본을 모아 중앙값과 퍼짐(표본 80%가 들어오는 반경)을 계산"""

    def __init__(self, min_samples=20, max_spread=2.0, window=60):
        self.min_samples, self.max_spread = min_samples, max_spread
        self.samples = deque(maxlen=window)

    def reset(self):
        self.samples.clear()

    def add(self, n, e):
        self.samples.append((n, e))

    def result(self):
        """(북, 동, 퍼짐, 표본 수, 확정 여부) 또는 None"""
        if not self.samples:
            return None
        a = np.array(self.samples)
        c = np.median(a, axis=0)
        spread = float(np.percentile(np.hypot(*(a - c).T), 80))
        return float(c[0]), float(c[1]), spread, len(a), len(a) >= self.min_samples and spread <= self.max_spread


class MovingTarget:
    """움직이는 차량의 위치·속도 추정 (등속 칼만 필터, 북·동 축 독립). noise: 좌표 표본 오차 m, accel: 차량 가속 정도 m/s²"""

    def __init__(self, noise=1.0, accel=1.5, gate=6.0, forget=3.0):
        self.noise, self.accel, self.gate, self.forget = noise, accel, gate, forget
        self.reset()

    def reset(self):
        self.t, self.x, self.p, self.count, self.missed = None, None, None, 0, 0

    def _predict(self, t):
        dt = t - self.t
        f = np.array([[1.0, dt], [0.0, 1.0]])
        q = self.accel**2 * np.array([[dt**4/4, dt**3/2], [dt**3/2, dt**2]])
        return f @ self.x, f @ self.p @ f.T + q

    def add(self, t, n, e):
        z = np.array([n, e])
        if self.t is not None and t <= self.t:
            return
        if self.t is None or t - self.t > self.forget:
            self.t, self.x, self.count, self.missed = t, np.array([z, [0.0, 0.0]]), 1, 0
            self.p = np.diag([self.noise**2, 5.0**2])
            return
        x, p = self._predict(t)
        if np.hypot(*(z - x[0])) > self.gate:
            self.missed += 1  # 튀는 값은 버림. 연속 5번이면 다른 차량으로 보고 처음부터
            if self.missed >= 5:
                self.reset()
            return
        k = p[:, 0] / (p[0, 0] + self.noise**2)
        self.t, self.x, self.p = t, x + np.outer(k, z - x[0]), p - np.outer(k, p[0])
        self.count, self.missed = self.count + 1, 0

    def at(self, t):
        """(북, 동, 북쪽 속도, 동쪽 속도, 위치 표준편차) 또는 None"""
        if self.t is None:
            return None
        x, p = self._predict(max(t, self.t))
        return float(x[0, 0]), float(x[0, 1]), float(x[1, 0]), float(x[1, 1]), float(math.sqrt(p[0, 0]))
