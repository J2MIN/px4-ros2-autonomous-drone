"""임무 판단 규칙 시험: 간단한 가상 드론으로 정상 흐름과 비정상 상황 확인"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rs4_person_tracker.target_mission import CMD_ORBIT, CMD_SET_NAV, HOLD, MISSION, ORBIT, Candidate, GimbalAim, MissionLogic, OrbitCenter, Telemetry, aim_pitch


class Sim:
    """명령에 반응하는 가상 드론 (원형 비행은 이상적인 원)"""

    def __init__(self):
        self.g, self.now, self.sent = MissionLogic(), 100.0, []
        self.tel = Telemetry(True, MISSION, True, False, 3, True, True, True, True, 90.0, (0.0, 0.0, -15.0), 15.0)
        self.obey, self.fly = True, True

    def offer(self, n=20.0, e=0.0, cid=7):
        self.g.offer(Candidate(cid, n, e, 36.77, 126.93, 0.8, 30, self.now))

    def run(self, sec, until=None):
        for _ in range(int(sec * 10)):
            self.now += 0.1
            if self.tel.nav == ORBIT and self.fly and self.g.candidate:
                c, (n, e, z) = self.g.candidate, self.tel.pos
                r, a = math.hypot(n-c.n, e-c.e), math.atan2(e-c.e, n-c.n)
                r += max(-0.3, min(0.3, self.g.cfg.radius-r))
                a += 0.1*self.g.cfg.speed/self.g.cfg.radius if abs(r-self.g.cfg.radius) < .5 else 0
                self.tel.pos = (c.n+r*math.cos(a), c.e+r*math.sin(a), z)
            for cmd, p in self.g.step(self.now, self.tel):
                self.sent.append((cmd, p))
                if self.obey:
                    self.tel.nav = ORBIT if cmd == CMD_ORBIT else int(p[0])
            if until and self.g.state == until:
                return True
        return until is None

    def approve(self, cid=7):
        return self.g.approve(cid, self.now, self.tel)


def test_full_flow():
    s = Sim(); s.offer(); s.run(2)
    assert s.sent == []                       # 승인 전에는 명령 없음
    assert s.approve()[0]
    assert s.run(100, 'SEARCH')
    assert [c for c, _ in s.sent] == [CMD_ORBIT, CMD_SET_NAV]
    p = s.sent[0][1]
    assert p[:3] == (5.0, 1.0, 0.0)  # 반경, 속도, 기수는 원 중심 and p[4:6] == (36.77, 126.93) and math.isnan(p[6])
    assert s.sent[1][1][0] == MISSION and s.tel.nav == MISSION and abs(s.g.swept) >= 360
    s.offer(22, 1, 9)                         # 같은 차량(추적 번호만 바뀜)
    assert s.g.state == 'SEARCH'
    s.offer(60, 0, 10)
    assert s.g.state == 'CANDIDATE'


@pytest.mark.parametrize('field,value,why', [
    ('fresh', False, '끊김'), ('armed', False, '시동'), ('nav', HOLD, 'Mission'), ('failsafe', True, '페일세이프'), ('gps_fix', 2, 'GPS'),
    ('pos_ok', False, '위치'), ('heading_ok', False, '방향'), ('rc_ok', False, '조종기'), ('time_ok', False, '시각'), ('battery', 39.0, '배터리'),
    ('pos', (-50.0, 0.0, -15.0), '거리'), ('height', 3.0, '높이'), ('height', 25.0, '높이')])
def test_blockers(field, value, why):
    s = Sim(); s.offer(); setattr(s.tel, field, value)
    ok, text = s.approve()
    assert not ok and why in text
    s.run(3)
    assert s.sent == []


def test_wrong_or_expired_candidate():
    s = Sim(); s.offer()
    assert not s.approve(8)[0]
    s.run(61)
    assert s.g.state == 'SEARCH' and not s.approve()[0]


def test_other_car_does_not_replace_candidate():
    s = Sim(); s.offer(); s.offer(40, 10, 8)
    assert (s.g.candidate.id, s.g.candidate.n) == (7, 20.0)


@pytest.mark.parametrize('nav', [2, 5, HOLD, MISSION])
def test_pilot_takeover(nav):
    """원형 비행 중 조종사가 모드를 바꾸면 이후 아무 명령도 보내지 않음"""
    s = Sim(); s.offer(); s.approve(); s.run(15)
    assert s.g.state == 'ORBIT'
    n = len(s.sent); s.tel.nav = nav; s.run(120)
    assert s.g.state == 'ABORT' and len(s.sent) == n
    s.offer(80, 0, 9)
    assert s.g.state == 'ABORT'               # 사람이 확인하기 전에는 다시 시작 안 함
    s.g.dismiss()
    assert s.g.state == 'SEARCH'


@pytest.mark.parametrize('change', [{'failsafe': True}, {'armed': False}])
def test_failsafe_aborts_silently(change):
    s = Sim(); s.offer(); s.approve(); s.run(15); n = len(s.sent)
    for k, v in change.items():
        setattr(s.tel, k, v)
    s.run(10)
    assert s.g.state == 'ABORT' and len(s.sent) == n


def test_rejected_and_ignored():
    s = Sim(); s.offer(); s.obey = False; s.approve(); s.run(.2)
    s.g.ack(CMD_ORBIT, False, s.now); s.run(5)
    assert s.g.state == 'ABORT' and len(s.sent) == 1
    s = Sim(); s.offer(); s.obey = False; s.approve(); s.run(10)
    assert s.g.state == 'ABORT' and len(s.sent) == 3 and s.tel.nav == MISSION


def test_never_reaches_circle():
    s = Sim(); s.offer(50); s.fly = False; s.approve(); s.run(70)
    assert s.g.state == 'ABORT' and s.sent[-1][1][0] == HOLD and s.tel.nav == HOLD


def test_resume_refused_goes_hold():
    s = Sim(); s.offer(); s.approve(); s.run(15); s.obey = False
    assert s.g.resume(s.now, s.tel)[0]
    s.run(8)
    assert s.g.state == 'ABORT' and s.sent[-1][1][0] == HOLD


def test_link_loss_during_orbit_waits():
    s = Sim(); s.offer(); s.approve(); s.run(15); n = len(s.sent)
    s.tel.fresh = False; s.run(5)
    assert s.g.state == 'ORBIT' and len(s.sent) == n
    s.tel.fresh = True
    assert s.run(100, 'SEARCH')


def test_resume_button():
    s = Sim(); s.offer()
    assert not s.g.resume(s.now, s.tel)[0]
    s.approve(); s.run(15)
    assert s.g.resume(s.now, s.tel)[0] and s.run(3, 'SEARCH') and s.tel.nav == MISSION


def orbit(**k):
    return {'radius': 10, 'speed': 2, 'laps': 2, 'clockwise': False, **k}


def test_orbit_settings_used():
    s = Sim(); s.offer(); s.run(1)
    assert s.g.set_orbit(orbit())[0] and s.approve()[0]
    assert s.run(5, 'ORBIT') and s.sent[0][1][:2] == (-10.0, 2.0)  # 음수 반경 = 반시계
    assert not s.g.set_orbit(orbit(radius=15))[0] and s.g.cfg.radius == 10  # 비행 중 변경 거부
    assert s.run(150, 'SEARCH') and abs(s.g.swept) >= 720


@pytest.mark.parametrize('bad', [{'radius': 4.9}, {'radius': 21}, {'radius': float('nan')}, {'radius': '10'}, {'radius': None}, {'radius': True}, {'speed': 0}, {'speed': 3.5},
                                 {'laps': 0}, {'laps': 1.5}, {'laps': 4}, {'clockwise': 1}, {'radius': 5, 'speed': 1.6}, {'radius': 20, 'speed': 1, 'laps': 3}])
def test_orbit_settings_rejected(bad):
    s = Sim(); before = vars(s.g.cfg).copy()
    ok, why = s.g.set_orbit(orbit(**bad))
    assert not ok and why and vars(s.g.cfg) == before


def test_slow_orbit_not_timed_out():
    s = Sim(); s.offer(n=40.0)
    assert s.g.set_orbit(orbit(radius=20, speed=1.5, laps=2))[0] and s.approve()[0]
    assert s.run(300, 'SEARCH') and s.tel.nav == MISSION  # 기본 180초보다 길어도 끝까지 돎


def test_practice_point():
    s = Sim(); s.offer(n=60.0)
    assert s.g.set_point(36.77, 126.93, 20.0, 0.0, s.now, s.tel)[0]
    c = s.g.candidate; s.offer(21, 1, 9); s.run(90)          # 가까운 차량이 보여도, 60초가 지나도 그대로
    assert s.g.candidate is c and c.manual and s.sent == []  # 승인 전에는 명령 없음
    assert not s.approve(7)[0] and s.approve(c.id)[0] and s.run(100, 'SEARCH')
    assert [k for k, _ in s.sent] == [CMD_ORBIT, CMD_SET_NAV] and s.sent[0][1][4:6] == (36.77, 126.93)
    assert s.g.set_point(36.77, 126.93, 20.0, 0.0, s.now, s.tel)[0] and s.g.candidate.id != c.id  # 같은 곳에서 다시 연습 가능
    s.g.dismiss()
    assert s.g.state == 'SEARCH' and s.g.visited == []


def test_practice_point_rules():
    s = Sim()
    assert not s.g.set_point(37, 127, 500.0, 0.0, s.now, s.tel)[0] and s.g.candidate is None
    assert s.g.set_point(37, 127, 100.0, 0.0, s.now, s.tel)[0] and '60 m' in s.approve(s.g.candidate.id)[1]  # 승인 조건은 차량과 같음
    s.g.set_point(37, 127, 20.0, 0.0, s.now, s.tel); s.tel.rc_ok = False
    assert '조종기' in s.approve(s.g.candidate.id)[1]
    s.tel.rc_ok = True; s.approve(s.g.candidate.id); s.run(3)
    assert s.g.state == 'ORBIT' and not s.g.set_point(37, 127, 5.0, 0.0, s.now, s.tel)[0]


def test_stop_after_restart():
    s = Sim(); s.tel.nav = ORBIT                     # 노드가 다시 켜져 기억은 없지만 드론은 도는 중
    ok, _ = s.g.stop(s.now, tel=s.tel)
    assert ok and s.run(5, 'ABORT') and s.tel.nav == HOLD and s.sent[0][1][0] == HOLD
    s = Sim()
    assert not s.g.stop(s.now, tel=s.tel)[0]         # 평소 임무 비행은 건드리지 않음
    s.tel.nav, s.tel.fresh = ORBIT, False
    assert not s.g.stop(s.now, tel=s.tel)[0]


def paused_sim():
    s = Sim(); s.g.auto_pause = True; s.offer(); s.run(1)
    assert s.g.paused == 'on' and s.tel.nav == HOLD and [p[0] for _, p in s.sent] == [HOLD]
    return s


def test_pause_then_orbit():
    s = paused_sim(); s.run(120)                              # 오래 기다려도 만료되거나 스스로 움직이지 않음
    assert s.g.state == 'CANDIDATE' and len(s.sent) == 1
    assert s.approve()[0] and s.run(100, 'SEARCH') and s.g.paused == ''
    assert [c for c, _ in s.sent] == [CMD_SET_NAV, CMD_ORBIT, CMD_SET_NAV] and s.tel.nav == MISSION


def test_pause_then_dismiss():
    s = paused_sim(); assert s.g.dismiss(s.now)[0] and s.run(5, 'SEARCH') and s.tel.nav == MISSION
    s.offer(21, 1, 9); s.run(3)
    assert s.g.state == 'SEARCH' and len(s.sent) == 2         # 같은 차량에서 다시 멈추지 않음
    s.offer(60, 0, 10); s.run(1)
    assert s.g.paused == 'on'                                 # 다른 차량에서는 멈춤


def test_pause_pilot_has_priority():
    s = paused_sim(); s.tel.nav = 2; s.run(5)
    assert s.g.state == 'ABORT' and s.tel.nav == 2 and len(s.sent) == 1
    s = paused_sim(); s.tel.nav = MISSION; s.run(5)           # 조종사가 임무를 다시 시작
    assert s.g.state == 'SEARCH' and s.g.near_visited(20, 0) and len(s.sent) == 1


def test_pause_only_when_orbit_is_possible():
    for field, value in (('battery', 30.0), ('rc_ok', False), ('nav', 2), ('height', 30.0), ('pos', (-50.0, 0.0, -15.0))):
        s = Sim(); s.g.auto_pause = True; setattr(s.tel, field, value); s.offer(); s.run(3)
        assert s.sent == [] and s.g.paused == ''
    s = Sim(); s.g.auto_pause = True; s.g.set_point(37, 127, 20.0, 0.0, s.now, s.tel); s.run(3)
    assert s.sent == []                                       # 연습 지점은 멈추지 않음


def test_pause_command_ignored_or_rejected():
    s = Sim(); s.g.auto_pause, s.obey = True, False; s.offer(); s.run(1)
    assert s.g.paused == 'req' and not s.approve()[0] and not s.g.dismiss(s.now)[0]
    s.run(9)
    assert len(s.sent) == 3 and s.g.paused == '' and s.g.state == 'CANDIDATE' and s.approve()[0]
    s = Sim(); s.g.auto_pause, s.obey = True, False; s.offer(); s.run(.2); s.g.ack(CMD_SET_NAV, False, s.now); s.run(5)
    assert len(s.sent) == 1 and s.g.paused == ''


def test_five_metre_flight():
    for h, ok in ((3.9, False), (4.0, True), (4.6, True), (5.0, True)):
        s = Sim(); s.tel.height, s.tel.pos = h, (0.0, 0.0, -h); s.offer(9.0)
        assert s.approve()[0] is ok
    assert s.run(100, 'SEARCH') and s.tel.nav == MISSION


def fly_aim(heights, pitch=0.0, ready=True, follow=True, radius=5.0):
    """가상 짐벌로 높이 변화에 따른 각도 확인. (마지막 각도, 명령 수, 조정기)"""
    a, now, n = GimbalAim(), 0.0, 0
    for h in heights:
        d = a.step(now, ready, h, radius, pitch)
        if d is not None:
            assert abs(d) <= 10
            n += 1
            pitch += d if follow else 0
        now += 0.1
    return pitch, n, a


def test_gimbal_follows_height():
    climb = [i*0.05 for i in range(100)] + [5.0]*200
    pitch, n, a = fly_aim(climb)
    assert abs(pitch - aim_pitch(5, 5)) < 1 and aim_pitch(5, 5) == pytest.approx(-40.2, abs=.1) and n < 12 and a.text == '맞음'
    assert fly_aim([5 + .15*math.sin(i) for i in range(600)], pitch)[1] == 0  # 높이가 조금 흔들려도 움직이지 않음
    assert abs(fly_aim([10.0]*300, pitch)[0] - aim_pitch(10, 5)) < 1


def test_gimbal_stays_on_ground_or_when_off():
    assert fly_aim([0.0, 1.0, 2.9]*50)[:2] == (0.0, 0) and fly_aim([5.0]*100, ready=False)[:2] == (0.0, 0)


def test_gimbal_asleep_does_not_flood():
    pitch, n, a = fly_aim([5.0]*300, follow=False)            # 30초 동안 반응 없음
    assert n <= 9 and '움직이지' in a.text


def test_center_picks_approved_car():
    c = OrbitCenter()
    near, other = (7, 10.5, 0.3, 5.0, -3.0), (1, 10.0, 3.2, -15.0, 0.0)
    dy, dp = c.step(10.0, 9.9, [other, near], (10, 0), 0.0, -27.0, -27.0)
    assert c.id == 7 and dy == pytest.approx(4) and dp == pytest.approx(-2.4)
    assert c.step(10.2, 10.1, [near], (10, 0), 4.0, -29.0, -27.0) is None              # 움직인 직후 영상은 쓰지 않음
    assert OrbitCenter().step(10.0, 9.9, [other], (10, 0), 0.0, -27.0, -27.0) is None  # 옆 차만 보이면 움직이지 않음


def test_center_limits_and_return():
    c, now, yaw, pitch = OrbitCenter(), 0.0, 0.0, -27.0
    for _ in range(60):                                                                # 계속 벗어나 있어도 한계에서 멈춤
        now += .5
        m = c.step(now, now - .05, [(1, 0, 0, 30.0, -30.0)], (0, 0), yaw, pitch, -27.0)
        yaw, pitch = (yaw + m[0], pitch + m[1]) if m else (yaw, pitch)
    assert yaw == pytest.approx(12, abs=.31) and pitch == pytest.approx(-35, abs=.31)
    for _ in range(10):
        now += 1.1
        m = c.back(now, yaw)
        yaw += m[0] if m else 0
    assert abs(yaw) < 1 and c.home is None and c.back(now + 5, yaw) is None
