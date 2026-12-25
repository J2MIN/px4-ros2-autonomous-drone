"""차량 따라가기 규칙 시험: 지시한 속도로 움직이는 간단한 가상 드론"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rs4_person_tracker.target_mission import CMD_SET_NAV, HOLD, MISSION, OFFBOARD, Candidate, MissionLogic, Moving, Telemetry


class Sim:
    def __init__(self, nav=MISSION):
        self.g, self.now, self.sent, self.seen = MissionLogic(), 100.0, [], True
        self.tel = Telemetry(True, nav, True, False, 3, True, True, True, True, 90.0, (0.0, 0.0, -12.0), 12.0)
        self.car, self.vel, self.speeds, self.sps, self.obey = [18.0, 6.0], (0.0, 0.0), [], [], True
        self.look()

    def look(self):
        if self.seen:
            self.g.moving = Moving(1, *self.car, *self.vel, 0.5, 50, self.now)

    def run(self, sec):
        for _ in range(int(sec*10)):
            self.now += .1
            self.car = [self.car[0]+self.vel[0]*.1, self.car[1]+self.vel[1]*.1]
            self.look()
            for cmd, p in self.g.step(self.now, self.tel):
                assert cmd == CMD_SET_NAV
                self.sent.append(int(p[0]))
                if self.obey:
                    self.tel.nav = int(p[0])
            sp = self.g.setpoint(self.now, self.tel)
            self.sps.append(sp)
            if sp and self.tel.nav == OFFBOARD:
                n, e, _ = self.tel.pos
                self.tel.pos, self.tel.vel, self.tel.heading = (n+sp[0]*.1, e+sp[1]*.1, sp[2]), sp[:2], sp[3]
                self.speeds.append(math.hypot(*sp[:2]))
            elif self.tel.nav == HOLD:
                self.tel.vel = (0.0, 0.0)

    def start(self):
        ok, text = self.g.follow(self.now, self.tel)
        assert ok, text
        self.run(3)
        assert self.g.state == 'FOLLOW' and self.tel.nav == OFFBOARD

    def dist(self):
        return math.hypot(self.tel.pos[0]-self.car[0], self.tel.pos[1]-self.car[1])


def test_nothing_sent_before_approval():
    s = Sim(); s.vel = (2, 0); s.run(5)
    assert s.sent == [] and not any(s.sps) and s.tel.nav == MISSION


def test_follow_moving_car():
    s = Sim(); s.vel = (3.0, 0.0); s.start(); s.run(25)
    assert abs(s.dist()-10) < 1 and max(s.speeds) <= 5.01
    nose = math.degrees(math.atan2(s.car[1]-s.tel.pos[1], s.car[0]-s.tel.pos[0]))
    assert abs((nose-s.tel.heading+180) % 360-180) < 5 and s.tel.pos[2] == -12.0
    s.vel = (0.0, 0.0); s.run(12)
    assert abs(s.dist()-10) < 1 and math.hypot(*s.tel.vel) < .3
    assert s.sent == [OFFBOARD]


def test_acceleration_limited_and_backs_off():
    s = Sim(); s.start()
    s.car = [s.tel.pos[0]+3, s.tel.pos[1]]; s.speeds.clear(); s.run(12)
    v = [x[:2] for x in s.sps if x]
    assert max(math.dist(a, b) for a, b in zip(v, v[1:])) <= .36 and s.dist() > 8.5


def test_sudden_stop_keeps_distance():
    s = Sim(); s.vel = (3.0, 0.0); s.start(); s.run(20); near = []
    old = s.g.moving
    s.vel = (0.0, 0.0)
    for i in range(60):                        # 차가 급정거했지만 추정 속도는 1초 늦게 줄어드는 상황
        s.run(.1); near.append(s.dist())
        if i < 10: s.g.moving = Moving(1, *s.car, 3.0, 0.0, .5, 50, s.now)
    assert min(near) > 6


def test_moving_car_cannot_be_orbited():
    s = Sim(); s.vel = (2.0, 0.0); s.look(); s.g.offer(Candidate(1, *s.car, 0, 0, .5, 30, s.now))
    ok, why = s.g.approve(1, s.now, s.tel)
    assert not ok and '움직이는' in why


def test_streams_before_mode_change():
    s = Sim(); s.g.follow(s.now, s.tel); s.run(1.2)
    assert s.sent == [] and all(s.sps)


def test_lost_car_stops_then_holds():
    s = Sim(); s.vel = (3.0, 0.0); s.start(); s.run(10)
    s.seen = False; s.run(3.5)
    assert s.g.state == 'FOLLOW' and math.hypot(*s.tel.vel) < .5       # 먼저 멈춰서 기다림
    s.run(2)
    assert s.tel.nav == HOLD and s.g.state == 'ABORT' and '놓쳤' in s.g.note
    s.sps.clear(); s.run(2)
    assert not any(s.sps)


def test_pilot_takeover_stops_everything():
    s = Sim(); s.start(); s.sent.clear(); s.tel.nav = 2; s.run(.2); s.sps.clear(); s.run(5)
    assert s.g.state == 'ABORT' and s.sent == [] and not any(s.sps) and s.tel.nav == 2


@pytest.mark.parametrize('field,value', [('battery', 25.0), ('rc_ok', False), ('pos_ok', False), ('heading_ok', False), ('height', 3.0),
                                         ('pos', (150.0, 0.0, -12.0))])
def test_unsafe_condition_holds(field, value):
    s = Sim(); s.start(); setattr(s.tel, field, value); s.run(1)
    assert s.tel.nav == HOLD and s.g.state == 'ABORT'


def test_failsafe_and_data_loss_stop_setpoints():
    s = Sim(); s.start(); s.tel.failsafe = True; s.run(.2); s.sps.clear(); s.run(1)
    assert s.g.state == 'ABORT' and not any(s.sps)
    s = Sim(); s.start(); s.tel.fresh = False; s.sps.clear(); s.run(1)
    assert not any(s.sps)


def test_time_limit():
    s = Sim(); s.start(); s.run(121)
    assert s.tel.nav == HOLD and '시간' in s.g.note


def test_user_stop_and_resume():
    s = Sim(); s.start(); assert s.g.stop(s.now)[0]; s.run(1)
    assert s.tel.nav == HOLD and s.sent[-1] == HOLD
    s = Sim(); s.start(); assert s.g.resume(s.now, s.tel)[0]; s.run(1)
    assert s.tel.nav == MISSION and s.g.state == 'SEARCH'
    s = Sim(HOLD); s.start(); assert not s.g.resume(s.now, s.tel)[0]


@pytest.mark.parametrize('change', [
    lambda s: setattr(s.tel, 'armed', False), lambda s: setattr(s.tel, 'nav', 2), lambda s: setattr(s.tel, 'gimbal_on', False),
    lambda s: setattr(s.tel, 'battery', 35.0), lambda s: setattr(s.g.moving, 'vn', 4.5), lambda s: setattr(s.g.moving, 'samples', 5),
    lambda s: setattr(s.g.moving, 't', s.now-2), lambda s: setattr(s.g.moving, 'n', 60.0), lambda s: setattr(s.g, 'state', 'ORBIT')])
def test_start_refused(change):
    s = Sim(); change(s)
    assert not s.g.follow(s.now, s.tel)[0]


def test_rejected_or_ignored_request():
    s = Sim(); s.g.follow(s.now, s.tel); s.g.ack(CMD_SET_NAV, False, s.now)
    assert s.g.state == 'ABORT'
    s = Sim(); s.obey = False; s.g.follow(s.now, s.tel); s.run(8)
    assert s.g.state == 'ABORT' and s.tel.nav == MISSION and len(s.sent) <= 3


def test_orbit_can_be_stopped():
    s = Sim(); s.g.offer(Candidate(1, 20, 0, 0, 0, .5, 30, s.now)); s.g.approve(1, s.now, s.tel); s.tel.nav = 21
    s.g.step(s.now, s.tel); assert s.g.state == 'ORBIT'
    s.g.stop(s.now); s.run(.5)
    assert s.tel.nav == HOLD and s.g.state == 'ABORT' and not any(s.sps)
