"""지상 실측: 화면에서 고른 바닥 점의 계산 위치를 줄자 값과 비교하고 카메라 장착 각도를 보정
기준: 카메라 렌즈 바로 아래 바닥 = (0, 0), 앞 = 드론 정면, 오른쪽 +"""
import json
import math
import threading
import time
from pathlib import Path

import numpy as np

from rs4_person_tracker.geolocate import Camera, locate


def position(cam, r, mount=(0.0, 0.0, 0.0)):
    """기록 r(u, v, height, gimbal) → (앞, 오른쪽, 하향각). 바닥을 볼 수 없는 방향이면 None"""
    # locate는 최소 높이 1 m라 낮은 책상 위 시험도 되도록 10배로 키워 계산한 뒤 되돌림
    p = locate(cam, r['u'], r['v'], (0.0, 0.0, -10.0*r['height']), 0.0, r['gimbal'], 0.0, 0.0, mount, min_depression=8.0)
    return None if p is None else (p[0]/10, p[1]/10, p[2])


def fit(cam, records):
    """장착 보정 (yaw, pitch, roll) 도: 거리에 비례한 오차 제곱합 최소 (Gauss-Newton).
    roll은 4점 이상일 때만 계산. 3점 미만이거나 풀리지 않으면 None"""
    if len(records) < 3:
        return None
    k = 3 if len(records) >= 4 else 2

    def residual(x):
        out = []
        for r in records:
            p = position(cam, r, (x[0], x[1], x[2] if k == 3 else 0.0))
            if p is None:
                return None
            d = max(math.hypot(r['forward'], r['right']), 0.3)
            out += [(p[0]-r['forward'])/d, (p[1]-r['right'])/d]
        return np.array(out)

    x = np.zeros(k)
    for _ in range(20):
        f, moved = residual(x), [residual(x+d) for d in .01*np.eye(k)]
        if f is None or any(m is None for m in moved):
            return None
        step = np.linalg.lstsq(np.column_stack([(m-f)/.01 for m in moved]), -f, rcond=None)[0]
        x = x + np.clip(step, -5, 5)
        if np.abs(step).max() < 1e-4:
            break
    return (float(x[0]), float(x[1]), float(x[2]) if k == 3 else 0.0) if np.abs(x).max() < 20 else None


class GroundCheck:
    def __init__(self, path):
        self.path, self.lock = Path(path), threading.Lock()
        self.records = json.loads(self.path.read_text()) if self.path.exists() else []

    def save(self):
        self.path.write_text(json.dumps(self.records, ensure_ascii=False, indent=1))

    def add(self, r):
        with self.lock:
            self.records.append({**r, 'id': max((x['id'] for x in self.records), default=0)+1, 'time': time.strftime('%F %T')})
            self.save()

    def delete(self, rid):
        with self.lock:
            self.records = [r for r in self.records if r['id'] != rid]
            self.save()

    def report(self, cam):
        with self.lock:
            rec = list(self.records)
        m = fit(cam, rec)

        def rows(mount):
            out = []
            for r in rec:
                p = position(cam, r, mount)
                d = math.hypot(r['forward'], r['right'])
                e = None if p is None else math.hypot(p[0]-r['forward'], p[1]-r['right'])
                out.append(None if e is None else {'forward': p[0], 'right': p[1], 'depression': p[2], 'error': e, 'percent': 100*e/max(d, .01)})
            return out

        return {'records': rec, 'raw': rows((0., 0., 0.)), 'mount': m, 'fitted': rows(m) if m else None}
