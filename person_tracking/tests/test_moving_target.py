"""움직이는 차량 추정 시험"""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rs4_person_tracker.geolocate import MovingTarget


def test_velocity_and_turn():
    m, rnd, n, e, err = MovingTarget(), random.Random(1), 0.0, 0.0, []
    for i in range(600):                       # 12Hz로 50초, 10초마다 90도 회전하는 3 m/s 차량
        a = math.radians(90 * (i // 120))
        n, e = n + 3*math.cos(a)/12, e + 3*math.sin(a)/12
        m.add(i/12, n+rnd.gauss(0, .6), e+rnd.gauss(0, .6))
        if i > 40:
            s = m.at(i/12)
            err.append(math.hypot(s[0]-n, s[1]-e))
    s = m.at(599/12)
    assert abs(math.hypot(s[2], s[3]) - 3) < .8 and sum(err)/len(err) < .7 and max(err) < 2


def test_outlier_and_switch():
    m = MovingTarget()
    for i in range(30):
        m.add(i/12, 10, 10)
    m.add(30/12, 40, 10)                       # 한 번 튄 값은 무시
    assert math.hypot(m.at(30/12)[0]-10, m.at(30/12)[1]-10) < .2
    for i in range(31, 60):
        m.add(i/12, 40, 10)                    # 계속 나오면 새 차량으로
    assert abs(m.at(5)[0]-40) < .5 and m.count < 30


def test_gap_resets():
    m = MovingTarget()
    for i in range(30):
        m.add(i/12, i/4, 0)
    m.add(20, 0, 0)
    assert m.count == 1 and m.at(20)[2] == 0
