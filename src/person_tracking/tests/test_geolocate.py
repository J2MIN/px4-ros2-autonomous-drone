import math
import random
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rs4_person_tracker.geolocate import Camera, Estimator, History, locate, rotation, to_latlon, to_ne

K = [384.46, 0, 326.97, 0, 384.07, 245.69, 0, 0, 1]  # 실제 D455 값
D = [-0.0565, 0.0671, -0.00082, 0.00087, -0.0220]


def pixel(cam, target, pos, heading, g):
    body = rotation(heading + g[0], g[1], g[2]).T @ (np.array(target) - np.array(pos))
    return cam.project(body)


@pytest.mark.parametrize('rot', [False, True])
def test_round_trip(rot):
    cam, rnd, used = Camera(K, D, 640, 480, rot), random.Random(1), 0
    for _ in range(3000):
        pos = (rnd.uniform(-50, 50), rnd.uniform(-50, 50), -rnd.uniform(5, 15))
        heading, g = rnd.uniform(-180, 180), (rnd.uniform(-30, 30), rnd.uniform(-80, -25), rnd.uniform(-5, 5))
        a, dist = math.radians(heading + g[0] + rnd.uniform(-20, 20)), rnd.uniform(1, 25)
        car = (pos[0] + dist*math.cos(a), pos[1] + dist*math.sin(a), 0.5 - 0.75)
        px = pixel(cam, car, pos, heading, g)
        if px is None or not (0 <= px[0] < 640 and 0 <= px[1] < 480):
            continue
        r = locate(cam, *px, pos, heading, g, ground_z=0.5)
        if r is None:
            continue
        used += 1
        assert math.hypot(r[0] - car[0], r[1] - car[1]) < 0.01
    assert used > 300


def test_direction_signs():
    """부호 실수 방지: 북쪽을 보고 45도 아래 → 북쪽 앞. 화면 오른쪽 → 동쪽. 짐벌 yaw + → 동쪽"""
    cam = Camera([400, 0, 320, 0, 400, 240, 0, 0, 1], [], 640, 480)
    loc = lambda u, v, g: locate(cam, u, v, (0, 0, -10.75), 0, g, 0)
    n, e, dep = loc(320, 240, (0, -45, 0))
    assert n == pytest.approx(10) and e == pytest.approx(0, abs=1e-6) and dep == pytest.approx(45)
    assert loc(420, 240, (0, -45, 0))[1] > 1
    assert loc(320, 240, (20, -45, 0))[1] > 1
    assert loc(320, 340, (0, -45, 0))[0] < n  # 화면 아래쪽 = 더 가까움


def test_rejects_unreliable():
    cam = Camera(K, D, 640, 480)
    assert locate(cam, 320, 240, (0, 0, -15), 0, (0, -10, 0), 0) is None  # 거의 수평
    assert locate(cam, 320, 240, (0, 0, -1), 0, (0, -60, 0), 0) is None   # 지면 근처


def test_error_budget():
    """고도 15 m, 하향각 45도: 각도 3도 + 고도 1 m 오차가 약 3 m 이내"""
    cam = Camera([400, 0, 320, 0, 400, 240, 0, 0, 1], [], 640, 480)
    ref = locate(cam, 320, 240, (0, 0, -15.75), 0, (0, -45, 0), 0)
    bad = locate(cam, 320, 240, (0, 0, -16.75), 0, (3, -42, 0), 0)
    assert math.hypot(bad[0] - ref[0], bad[1] - ref[1]) < 3.2


def test_history():
    h = History(angles=(1,))
    h.add(10.0, (0.0, 170.0)); h.add(10.1, (1.0, -170.0))
    v = h.at(10.05)
    assert v[0] == pytest.approx(0.5) and abs(v[1]) == pytest.approx(180)
    assert h.at(9.9) is None and h.at(10.2) is None
    h.add(11.0, (2.0, -170.0))
    assert h.at(10.5) is None  # 간격이 큰 구간은 보간하지 않음
    h.add(5.0, (0.0, 0.0))     # 시계가 뒤로 점프
    assert h.t == [5.0]


def test_estimator():
    e, rnd = Estimator(), random.Random(2)
    for _ in range(19):
        e.add(10 + rnd.gauss(0, .5), 5 + rnd.gauss(0, .5))
    assert not e.result()[4]
    e.add(40, 40)  # 튀는 값 하나
    r = e.result()
    assert r[4] and math.hypot(r[0] - 10, r[1] - 5) < 0.5
    wide = Estimator()
    for _ in range(40):
        wide.add(rnd.uniform(-10, 10), rnd.uniform(-10, 10))
    assert not wide.result()[4]


def test_latlon():
    lat, lon = to_latlon(100, 100, 36.77, 126.93)
    assert (lat - 36.77) * 111195 == pytest.approx(100, abs=.1)
    assert (lon - 126.93) * 111195 * math.cos(math.radians(36.77)) == pytest.approx(100, abs=.1)


@pytest.mark.parametrize('n,e', [(0, 0), (12.3, -45.6), (-180, 90), (3000, 3000)])
def test_latlon_round_trip(n, e):
    assert to_ne(*to_latlon(n, e, 36.77, 126.93), 36.77, 126.93) == pytest.approx((n, e), abs=1e-2)
