"""차량 좌표 계산 → 사람 승인 → PX4 원형 비행(주차 차량) 또는 따라가기(움직이는 차량, Offboard) → 임무 복귀

- 드론에 명령을 보내는 유일한 노드. 기본은 좌표만 계산. 원형 비행·따라가기는 웹에서 PIN으로 켬
- 따라가기는 allow_follow=true로 실행했을 때만 켤 수 있음 (실제 드론에서는 비행 시험 전까지 잠금)
- 판단 규칙(MissionLogic)은 ROS 없이 시험 가능: tests/test_target_mission.py
"""
import json
import math
import os
from collections import deque
from dataclasses import dataclass, field

from .geolocate import Camera, Estimator, History, MovingTarget, locate, to_latlon, to_ne, wrap180

MISSION, HOLD, OFFBOARD, ORBIT = 3, 4, 14, 21  # vehicle_status.nav_state
CMD_ORBIT, CMD_SET_NAV = 34, 100001


@dataclass
class Config:
    radius: float = 5.0          # 차량 중심에서의 수평 거리 m
    speed: float = 1.0           # 작은 원에서 기수가 중심을 따라가도록 느리게 (한 바퀴 약 31초)
    laps: float = 1.0
    clockwise: bool = True       # 위에서 볼 때 시계 방향
    max_distance: float = 60.0
    min_battery: float = 40.0
    candidate_ttl: float = 60.0
    visited_radius: float = 10.0
    entry_timeout: float = 60.0
    total_timeout: float = 180.0
    max_height: float = 20.0
    min_height: float = 4.0      # 5 m 비행에서 높이가 흔들려도 승인되게 (2026-12-24 결정, 전에는 5)
    # 따라가기 (움직이는 차량)
    follow_distance: float = 10.0    # 차량과 유지할 수평 거리 m
    follow_speed: float = 5.0        # 드론 최대 속도 m/s
    follow_accel: float = 2.0        # 속도 변화 제한 m/s²
    follow_brake: float = 3.5        # 느려질 때의 제한 (멈추는 쪽은 더 빠르게)
    follow_min: float = 6.0          # 이보다 가까우면 차량 쪽으로 가지 않음
    follow_lost: float = 4.0         # 이 시간 동안 차량이 안 보이면 정지
    follow_time: float = 120.0       # 최대 따라가기 시간
    follow_range: float = 100.0      # 시작 위치에서 이보다 멀어지면 정지
    follow_battery: float = 30.0     # 따라가는 중 이 아래로 떨어지면 정지

    @property
    def orbit_seconds(self):
        """원을 도는 데 걸리는 예상 시간 (진입 시간 제외)"""
        return 2 * math.pi * self.radius * self.laps / self.speed


# 웹에서 바꿀 수 있는 원형 비행 설정과 허용 범위
ORBIT_LIMITS = {'radius': (5.0, 20.0), 'speed': (0.5, 3.0), 'laps': (1, 3)}
MAX_TURN, MAX_ORBIT_SECONDS = 0.3, 180.0  # 기수가 중심을 따라갈 수 있는 회전 속도 rad/s(약 17도/초), 도는 시간 상한


def orbit_error(d):
    """원형 비행 설정이 잘못됐으면 이유, 괜찮으면 빈 문자열"""
    names = {'radius': ('반경', 'm'), 'speed': ('속도', 'm/s'), 'laps': ('바퀴 수', '바퀴')}
    if not isinstance(d, dict) or type(d.get('clockwise')) is not bool:
        return '방향을 선택하세요'
    for k, (lo, hi) in ORBIT_LIMITS.items():
        v, (name, unit) = d.get(k), names[k]
        if type(v) not in (int, float) or not lo <= v <= hi:  # NaN도 여기서 걸림
            return f'{name}: {lo:g}~{hi:g} {unit} 사이로 입력하세요'
    if d['laps'] != int(d['laps']):
        return '바퀴 수는 1, 2, 3 중에서 고르세요'
    if d['speed'] / d['radius'] > MAX_TURN + 1e-9:
        return f"반경 {d['radius']:g} m에서는 속도 {d['radius'] * MAX_TURN:.1f} m/s 이하로 하세요 (기수가 차량을 못 따라가요)"
    if 2 * math.pi * d['radius'] * d['laps'] / d['speed'] > MAX_ORBIT_SECONDS:
        return f'도는 시간이 {MAX_ORBIT_SECONDS:.0f}초를 넘어요. 속도를 높이거나 반경·바퀴 수를 줄이세요'
    return ''


@dataclass
class Telemetry:
    fresh: bool = False          # 드론 정보가 1초 이내로 최신인가
    nav: int = -1
    armed: bool = False
    failsafe: bool = False
    gps_fix: int = 0
    heading_ok: bool = False
    pos_ok: bool = False
    rc_ok: bool = False
    time_ok: bool = False        # 드론 데이터의 시각이 라즈베리파이와 맞는가
    battery: float = 0.0         # %
    pos: tuple = (0.0, 0.0, 0.0)  # 북, 동, 아래
    height: float = 0.0          # 지면 기준 높이
    vel: tuple = (0.0, 0.0)      # 북, 동 속도
    heading: float = 0.0         # 도
    gimbal_on: bool = True       # 짐벌 자동 추적 켜짐


@dataclass
class Candidate:
    id: int
    n: float
    e: float
    lat: float
    lon: float
    spread: float
    samples: int
    seen: float
    manual: bool = False  # 사람이 직접 정한 연습 지점 (차량 아님)


@dataclass
class Moving:
    """움직이는 차량 추정값. t 시각의 위치·속도"""
    id: int
    n: float
    e: float
    vn: float
    ve: float
    sigma: float
    samples: int
    t: float

    @property
    def speed(self):
        return math.hypot(self.vn, self.ve)


@dataclass
class MissionLogic:
    cfg: Config = field(default_factory=Config)
    state: str = 'SEARCH'        # SEARCH, CANDIDATE, ORBIT_REQ, ORBIT, FOLLOW_REQ, FOLLOW, RESUME_REQ, STOP_REQ, ABORT
    note: str = ''
    candidate: Candidate = None
    visited: list = field(default_factory=list)
    swept: float = 0.0
    on_circle: bool = False
    _t0: float = 0.0             # 현재 단계 시작 시각
    _orbit_t: float = 0.0
    _angle: float = None
    _tries: int = 0
    _sent: float = 0.0
    moving: Moving = None        # 가장 최근 차량 추정값 (따라가기용)
    _mode: int = ORBIT           # 지금 우리가 쓰는 비행 모드 (ORBIT 또는 OFFBOARD)
    _from: int = MISSION         # 따라가기를 시작할 때의 모드
    _start: tuple = (0.0, 0.0)
    _point: int = 0
    auto_pause: bool = False     # 차량을 발견하면 그 자리에 멈춰 승인을 기다림
    paused: str = ''             # '' 안 멈춤, 'req' 멈추는 중, 'on' 멈춰서 기다리는 중
    _pause_tried: bool = False   # 같은 후보에서 한 번만 시도
    _pause_t: float = 0.0
    _z: float = 0.0
    _follow_t: float = 0.0
    _cmd_v: tuple = None         # 마지막으로 보낸 속도·기수
    _cmd_yaw: float = 0.0
    _cmd_t: float = 0.0

    # ----- 후보 -----
    def near_visited(self, n, e):
        return any(math.hypot(n-a, e-b) < self.cfg.visited_radius for a, b in self.visited)

    def offer(self, c):
        """좌표가 확정된 차량을 후보로 등록·갱신. 비행 중(승인 후)에는 바꾸지 않음"""
        if self.state not in ('SEARCH', 'CANDIDATE') or self.near_visited(c.n, c.e):
            return
        if self.candidate and self.candidate.manual:
            return  # 연습 지점을 정해 두면 지나가다 본 차량으로 바뀌지 않음
        # 다른 차량이 잠깐 잡혀도 화면의 후보가 몰래 바뀌지 않게: 기존 후보는 만료·무시 전까지 유지
        if self.candidate and self.candidate.id != c.id and math.hypot(self.candidate.n-c.n, self.candidate.e-c.e) > 5:
            return
        if self.candidate:
            c.id = self.candidate.id  # 추적 번호가 바뀌어도 같은 자리면 같은 후보
        else:
            self._pause_tried = False
        self.candidate, self.state = c, 'CANDIDATE'

    def set_point(self, lat, lon, n, e, now, tel):
        """차량 대신 돌 연습 지점. 승인 전까지는 드론에 아무 명령도 보내지 않음"""
        if self.state not in ('SEARCH', 'CANDIDATE'):
            return False, '비행 동작이 끝난 뒤(중단됐다면 「중단 확인」 뒤)에 정할 수 있습니다'
        if self.paused:
            return False, '발견한 차량을 먼저 승인하거나 무시하세요'
        dist = math.hypot(n-tel.pos[0], e-tel.pos[1])
        if dist > 200:
            return False, f'드론에서 {dist:.0f} m 떨어져 있어요. 좌표를 확인하세요 (200 m 이내)'
        self._point = self._point % 1000 + 1
        self.candidate, self.state = Candidate(-self._point, n, e, lat, lon, 0.0, 0, now, True), 'CANDIDATE'
        self.note = '연습 지점'
        return True, f'연습 지점을 정했습니다 · 드론에서 {dist:.0f} m'

    def dismiss(self, now=0.0):
        if self.paused == 'req':
            return False, '드론이 멈추는 중입니다. 잠시 뒤 다시 누르세요'
        if self.paused:  # 멈춰서 기다리던 중: 임무로 돌려보냄
            self.paused, self._mode = '', HOLD
            self._enter('RESUME_REQ', now)
            self._tries, self._sent, self.note = 0, -1e9, '무시하고 임무 계속'
            return True, '무시하고 임무를 이어갑니다'
        if self.state == 'CANDIDATE' and self.candidate.manual:
            self.candidate, self.state, self.note = None, 'SEARCH', '연습 지점을 취소했습니다'
        elif self.state == 'CANDIDATE':
            self.visited.append((self.candidate.n, self.candidate.e))
            self.candidate, self.state, self.note = None, 'SEARCH', '후보를 무시했습니다'
        elif self.state == 'ABORT':
            self.candidate, self.state, self.note = None, 'SEARCH', ''
        return True, '무시했습니다'

    def blockers(self, tel):
        """승인할 수 없는 이유 목록 (비어 있으면 가능)"""
        c, g = self.candidate, self.cfg
        if c is None:
            return ['후보 없음']
        dist = math.hypot(c.n-tel.pos[0], c.e-tel.pos[1])
        return [w for bad, w in self._common(tel, (MISSION, HOLD) if self.paused == 'on' else (MISSION,), 'Mission 모드 아님') + [
            (self.paused == 'req', '드론이 멈추는 중'),
            (dist > g.max_distance, f'거리 {g.max_distance:.0f} m 초과'),
            (bool(not c.manual and self.moving and self.moving.samples >= 20 and self.moving.speed > 1.0 and self.moving.t >= c.seen - 3), '차량이 움직이는 중')] if bad]

    def follow_blockers(self, now, tel):
        """따라가기를 시작할 수 없는 이유 목록"""
        m, g = self.moving, self.cfg
        if self.state not in ('SEARCH', 'CANDIDATE') or self.paused == 'req':
            return ['다른 비행 동작 중']
        if m is None or now - m.t > 1.0 or m.samples < 20:
            return ['차량이 안정적으로 보이지 않음']
        dist = math.hypot(m.n-tel.pos[0], m.e-tel.pos[1])
        return [w for bad, w in self._common(tel, (MISSION, HOLD), 'Mission·Hold 모드 아님') + [
            (not tel.gimbal_on, '짐벌 자동 추적 꺼짐'), (m.sigma > 1.5, '차량 위치 불확실'),
            (m.speed > g.follow_speed - 1, '차량이 너무 빠름'), (dist > 40, '거리 40 m 초과')] if bad]

    def _common(self, tel, modes, mode_text):
        g = self.cfg
        return [(not tel.fresh, '드론 정보 끊김'), (not tel.armed, '시동 꺼짐'), (tel.nav not in modes, mode_text),
                (tel.failsafe, '페일세이프'), (tel.gps_fix < 3, 'GPS 3D 아님'), (not tel.pos_ok, '위치 불확실'),
                (not tel.heading_ok, '방향 불확실'), (not tel.rc_ok, '조종기 없음'), (not tel.time_ok, '드론 시각 불일치'),
                (tel.battery < g.min_battery, f'배터리 {g.min_battery:.0f}% 미만'),
                (not g.min_height <= tel.height <= g.max_height, f'높이 {g.min_height:.0f}~{g.max_height:.0f} m 밖')]

    # ----- 사람의 명령 -----
    def approve(self, cid, now, tel):
        if self.state != 'CANDIDATE' or self.candidate.id != cid:
            return False, '승인할 후보가 없거나 바뀌었습니다'
        why = self.blockers(tel)
        if why:
            return False, ' · '.join(why)
        self._enter('ORBIT_REQ', now)
        self._tries, self._sent, self._mode = 0, -1e9, ORBIT
        self.note = '원형 비행 요청'
        return True, self.note

    def set_orbit(self, d):
        """원형 비행 설정 변경. 우리가 드론을 움직이는 중에는 바꾸지 않음"""
        if self.flying:
            return False, '비행 동작 중에는 바꿀 수 없습니다'
        why = orbit_error(d)
        if why:
            return False, why
        g = self.cfg
        g.radius, g.speed, g.laps, g.clockwise = float(d['radius']), float(d['speed']), float(d['laps']), d['clockwise']
        return True, f"설정했습니다 · 반경 {g.radius:g} m, 속도 {g.speed:g} m/s, {g.laps:.0f}바퀴, {'시계' if g.clockwise else '반시계'} 방향"

    def resume(self, now, tel):
        """임무 복귀 버튼: 원형 비행·따라가기 중일 때만"""
        if self.state == 'FOLLOW':
            if self._from != MISSION:
                return False, '임무 중에 시작한 것이 아니어서 「정지」만 할 수 있습니다'
            self._enter('RESUME_REQ', now)
            self._tries, self._sent, self.note = 0, -1e9, '임무 복귀 요청'
            return True, self.note
        if tel.fresh and tel.nav == ORBIT and self.state in ('ORBIT', 'ORBIT_REQ', 'ABORT'):
            self._enter('RESUME_REQ', now)
            self._tries, self._sent = 0, -1e9
            return True, '임무 복귀 요청'
        return False, '원형 비행 중이 아닙니다'

    def follow(self, now, tel):
        """따라가기 승인"""
        why = self.follow_blockers(now, tel)
        if why:
            return False, ' · '.join(why)
        self._enter('FOLLOW_REQ', now)
        self._tries, self._sent, self._mode, self._from = 0, -1e9, OFFBOARD, tel.nav
        self._start, self._z, self.candidate = tel.pos[:2], tel.pos[2], None
        self._cmd_v, self._cmd_yaw, self._cmd_t = tel.vel, tel.heading, now
        self.paused = ''
        self.note = '따라가기 요청'
        return True, self.note

    @property
    def flying(self):
        """우리가 드론을 움직이고 있는 단계인가"""
        return self.state in ('ORBIT_REQ', 'ORBIT', 'FOLLOW_REQ', 'FOLLOW', 'RESUME_REQ', 'STOP_REQ')

    def can_stop(self, tel):
        """우리가 움직이는 중이거나, 프로그램이 다시 켜져 기억이 없어도 드론이 원형 비행 중이면 멈출 수 있음"""
        return self.state != 'STOP_REQ' and (self.flying or tel is not None and tel.fresh and tel.armed and tel.nav == ORBIT)

    def stop(self, now, why='사용자 정지', tel=None):
        """그 자리에 멈춤(Hold)"""
        if not self.can_stop(tel):
            return False, '멈출 비행 동작이 없습니다'
        self._enter('STOP_REQ', now)
        self._tries, self._sent, self.note = 0, -1e9, why
        return True, '정지 요청'

    def setpoint(self, now, tel):
        """Offboard 지시값 (북 속도, 동 속도, 고도 z, 기수 도). 보낼 필요가 없으면 None → PX4가 신호 끊김으로 처리"""
        if self._mode != OFFBOARD or not tel.fresh or self.state not in ('FOLLOW_REQ', 'FOLLOW', 'RESUME_REQ', 'STOP_REQ'):
            return None
        g, m, want, yaw = self.cfg, self.moving, (0.0, 0.0), self._cmd_yaw
        if self.state == 'FOLLOW_REQ':
            want = tel.vel  # 모드가 바뀌는 순간 속도가 튀지 않게
        elif self.state == 'FOLLOW' and m and now - m.t < 1.5:
            age = now - m.t
            dn, de = tel.pos[0] - (m.n + m.vn*age), tel.pos[1] - (m.e + m.ve*age)
            d = max(0.5, math.hypot(dn, de))
            un, ue = dn/d, de/d  # 차량 → 드론 방향
            yaw = math.degrees(math.atan2(-de, -dn))
            vn, ve = (m.vn, m.ve) if m.speed > 0.4 else (0.0, 0.0)  # 서 있는 차량의 추정 흔들림은 무시
            toward = -(vn*un + ve*ue)
            if toward > 0:  # 차량 쪽으로 가는 성분은 유지 거리보다 가까워질수록 줄임 (차량이 급정거해도 덜 다가감)
                cut = toward * (1 - max(0.0, min(1.0, (d - g.follow_min) / (g.follow_distance - g.follow_min))))
                vn, ve = vn + cut*un, ve + cut*ue
            gap = g.follow_distance - d
            k = max(-2.0, min(3.0, (0.8 if gap > 0 else 0.5) * gap))  # 가까우면 물러나고 멀면 다가감
            want = (vn + k*un, ve + k*ue)
            v = math.hypot(*want)
            if v > g.follow_speed:
                want = (want[0]*g.follow_speed/v, want[1]*g.follow_speed/v)
        dt = max(0.0, min(0.3, now - self._cmd_t))
        dv = (want[0]-self._cmd_v[0], want[1]-self._cmd_v[1])
        limit = g.follow_brake if math.hypot(*want) < math.hypot(*self._cmd_v) or self.state == 'FOLLOW' and m and dv[0]*(tel.pos[0]-m.n) + dv[1]*(tel.pos[1]-m.e) > 0 else g.follow_accel
        f = min(1.0, limit*dt / max(1e-6, math.hypot(*dv)))
        self._cmd_v = (self._cmd_v[0] + f*dv[0], self._cmd_v[1] + f*dv[1])
        self._cmd_yaw = wrap180(self._cmd_yaw + max(-45*dt, min(45*dt, wrap180(yaw - self._cmd_yaw))))
        self._cmd_t = now
        return (*self._cmd_v, self._z, self._cmd_yaw)

    # ----- 진행 -----
    def _enter(self, state, now):
        self.state, self._t0 = state, now

    def _abort(self, why, now):
        self._enter('ABORT', now)
        self.paused = ''
        self.note = '중단: ' + why
        return []

    def _orbit_cmd(self):
        c, g, nan = self.candidate, self.cfg, float('nan')
        # 반경의 부호 = 도는 방향(양수 시계), 고도 NaN = 지금 높이 유지, param3 0 = 기수를 원 중심으로
        return (CMD_ORBIT, (g.radius if g.clockwise else -g.radius, g.speed, 0.0, nan, c.lat, c.lon, nan))

    @staticmethod
    def _nav_cmd(nav):
        nan = float('nan')
        return (CMD_SET_NAV, (float(nav), nan, nan, nan, nan, nan, nan))

    def _send(self, cmd, now):
        """응답이 없으면 1초 간격으로 최대 3번"""
        if now - self._sent >= 1.0 and self._tries < 3:
            self._tries, self._sent = self._tries + 1, now
            return [cmd]
        return []

    def ack(self, command, accepted, now):
        if not accepted and ((command == CMD_ORBIT and self.state == 'ORBIT_REQ') or (command == CMD_SET_NAV and self.state in ('RESUME_REQ', 'FOLLOW_REQ'))):
            self._abort('드론이 명령을 거부했습니다', now)
        elif not accepted and command == CMD_SET_NAV and self.paused == 'req':
            self.paused, self.note = '', '멈추지 못해 임무를 계속합니다'

    def _pause_step(self, now, tel):
        """후보가 있을 때: 드론을 멈추고(Hold) 사람을 기다림. 스스로 임무로 돌아가지 않음"""
        if not self.paused:
            if self.auto_pause and not self._pause_tried and not self.candidate.manual and not self.blockers(tel):
                self.paused, self._pause_tried, self._pause_t = 'req', True, now
                self._tries, self._sent, self.note = 0, -1e9, '차량 발견, 멈추는 중'
                return self._send(self._nav_cmd(HOLD), now)
            return []
        if not tel.fresh:
            return []
        if tel.failsafe:
            return self._abort('드론 페일세이프', now)
        if not tel.armed:
            return self._abort('시동 꺼짐', now)
        if tel.nav == HOLD:
            if self.paused == 'req':
                self.paused, self.note = 'on', '멈춰서 승인을 기다리는 중'
            return []
        if tel.nav != MISSION:
            return self._abort('조종사가 모드를 바꿨습니다', now)
        if self.paused == 'on':  # 조종사가 임무를 다시 시작함
            self.paused = ''
            self.visited.append((self.candidate.n, self.candidate.e))
            self.candidate, self.state, self.note = None, 'SEARCH', '조종사가 임무를 이어갔습니다'
            return []
        if now - self._pause_t > 4:
            self.paused, self.note = '', '멈추지 못해 임무를 계속합니다'
            return []
        return self._send(self._nav_cmd(HOLD), now)

    def step(self, now, tel):
        """약 10Hz로 호출. 보낼 명령 [(번호, 7개 인자)] 반환"""
        c = self.candidate
        if self.state == 'CANDIDATE' and not c.manual and not self.paused and now - c.seen > self.cfg.candidate_ttl:
            self.candidate, self.state, self.note = None, 'SEARCH', '후보 만료'
        if self.state == 'CANDIDATE':
            return self._pause_step(now, tel)
        if self.state in ('SEARCH', 'ABORT'):
            return []  # 중단 후에는 어떤 명령도 보내지 않음
        if not tel.fresh:
            if now - self._t0 > 3 and self.state not in ('ORBIT', 'FOLLOW'):
                return self._abort('드론 정보 끊김', now)
            return []  # 원형 비행 중 잠깐 끊김: 모드를 모르므로 명령하지 않고 기다림
        if tel.failsafe:
            return self._abort('드론 페일세이프', now)
        if not tel.armed:
            return self._abort('시동 꺼짐', now)

        if self.state == 'STOP_REQ':
            if tel.nav == HOLD:
                return self._abort(self.note, now)
            if tel.nav not in (ORBIT, OFFBOARD, self._from, MISSION):
                return self._abort('조종사가 모드를 바꿨습니다', now)
            if now - self._t0 > 4:
                return self._abort('정지 실패, 조종기로 멈추세요', now)
            return self._send(self._nav_cmd(HOLD), now)

        if self.state == 'FOLLOW_REQ':
            if tel.nav == OFFBOARD:
                self._enter('FOLLOW', now)
                self._follow_t, self.note = now, '따라가는 중'
                return []
            if tel.nav != self._from:
                return self._abort('조종사가 모드를 바꿨습니다', now)
            if now - self._t0 > 6:
                return self._abort('따라가기가 시작되지 않았습니다', now)
            # PX4는 지시값이 1초 이상 들어온 뒤에만 Offboard로 바꿔 줌
            return self._send(self._nav_cmd(OFFBOARD), now) if now - self._t0 > 1.5 else []

        if self.state == 'FOLLOW':
            m, g = self.moving, self.cfg
            if tel.nav != OFFBOARD:
                return self._abort('조종사가 모드를 바꿨습니다', now)
            for bad, why in ((not m or now - m.t > g.follow_lost, '차량을 놓쳤습니다'), (tel.battery < g.follow_battery, '배터리 부족'),
                             (not tel.pos_ok or not tel.heading_ok, '위치·방향 불확실'), (not tel.rc_ok, '조종기 끊김'),
                             (tel.height < 4.0, '고도가 너무 낮음'), (now - self._follow_t > g.follow_time, '최대 시간 도달'),
                             (math.hypot(tel.pos[0]-self._start[0], tel.pos[1]-self._start[1]) > g.follow_range, '시작 위치에서 너무 멀어짐'),
                             (m and math.hypot(tel.pos[0]-m.n, tel.pos[1]-m.e) > 50, '차량과 너무 멀어짐')):
                if bad:
                    self.stop(now, why)
                    return self._send(self._nav_cmd(HOLD), now)
            self.note = '따라가는 중' if now - m.t < 1.5 else '차량이 안 보여 멈춰서 기다리는 중'
            return []

        if self.state == 'ORBIT_REQ':
            if tel.nav == ORBIT:
                self._enter('ORBIT', now)
                self.paused = ''
                self._orbit_t, self.swept, self._angle, self.on_circle = now, 0.0, None, False
                self.note = '원으로 진입 중'
                return []
            if tel.nav != (HOLD if self.paused else MISSION):
                return self._abort('조종사가 모드를 바꿨습니다', now)
            if now - self._t0 > 4:
                return self._abort('원형 비행이 시작되지 않았습니다', now)
            return self._send(self._orbit_cmd(), now)

        if self.state == 'ORBIT':
            if tel.nav != ORBIT:
                return self._abort('조종사가 모드를 바꿨습니다', now)
            dn, de = tel.pos[0]-c.n, tel.pos[1]-c.e
            if not self.on_circle and abs(math.hypot(dn, de) - self.cfg.radius) < min(3.0, self.cfg.radius/2):
                self.on_circle, self.note = True, '원형 비행 중'
            if self.on_circle:
                a = math.degrees(math.atan2(de, dn))
                if self._angle is not None:
                    self.swept += wrap180(a - self._angle)
                self._angle = a
                if abs(self.swept) >= 360 * self.cfg.laps:
                    self._enter('RESUME_REQ', now)
                    self._tries, self._sent, self.note = 0, -1e9, f'{self.cfg.laps:.0f}바퀴 완료, 임무 복귀 요청'
                    return self._send(self._nav_cmd(MISSION), now)
            late = not self.on_circle and now - self._orbit_t > self.cfg.entry_timeout
            if late or now - self._orbit_t > max(self.cfg.total_timeout, self.cfg.entry_timeout + 1.6 * self.cfg.orbit_seconds):
                self._abort('시간 초과, Hold로 전환', now)
                return [self._nav_cmd(HOLD)]
            return []

        # RESUME_REQ
        if tel.nav == MISSION:
            if c and not c.manual:
                self.visited.append((c.n, c.e))
            self.candidate = None
            self._enter('SEARCH', now)
            self.note = '임무로 복귀했습니다'
            return []
        if tel.nav != self._mode:
            return self._abort('조종사가 모드를 바꿨습니다', now)
        if now - self._t0 > 5:
            self._abort('임무 복귀 실패, Hold로 전환', now)
            return [self._nav_cmd(HOLD)]
        return self._send(self._nav_cmd(MISSION), now)


def aim_pitch(height, radius):
    """원 위에서 라이다가 차량 전체를 향하는 짐벌 각도 (화면의 「짐벌 맞추기」와 같은 식)"""
    a = math.degrees(math.atan2(height, radius - 1.5))
    b = math.degrees(math.atan2(height - 1.5, radius + 1.5))
    return -max(5.0, min(60.0, (a + b) / 2 - 1.5))


class GimbalAim:
    """이륙하면 높이와 반경에 맞춰 짐벌을 조금씩 내림. step()은 이번에 움직일 각도(도), 움직이지 않으면 None"""
    MIN_HEIGHT, START, DONE = 3.0, 3.0, 1.0   # 3 m부터 작동, 3도 넘게 틀어지면 시작, 1도 안이면 끝

    def __init__(self):
        self.target, self.text = None, ''
        self.reset()

    def reset(self):
        self.moving, self.next, self.last, self.fails, self.retry = False, 0.0, None, 0, 0.0

    def step(self, now, ready, height, radius, pitch):
        self.target = aim_pitch(height, radius) if ready and height >= self.MIN_HEIGHT else None
        if self.target is None or pitch is None:
            self.reset()
            self.text = ''
            return None
        err = self.target - pitch
        if abs(err) < self.DONE:
            self.reset()
            self.text = '맞음'
            return None
        if now < self.retry or now < self.next or not self.moving and abs(err) <= self.START:
            return None
        self.fails = self.fails + 1 if self.last is not None and abs(pitch - self.last) < 0.5 else 0
        if self.fails >= 4:  # 절전 등으로 움직이지 않음: 15초 쉬었다가 다시 시도
            self.reset()
            self.retry, self.text = now + 15, '짐벌이 움직이지 않아요 (절전인지 확인)'
            return None
        self.moving, self.last, self.next, self.text = True, pitch, now + 1.7, '맞추는 중'
        return max(-10.0, min(10.0, err))


class OrbitCenter:
    """원형 비행 중 승인한 차량을 화면 중앙에 맞춤. 여러 대가 보이면 계산한 좌표가 승인한 좌표와 가장 가까운 차를 고름"""
    GATE, KEEP = 2.5, 4.0            # 처음 고를 때 / 이미 따라가던 차의 허용 거리(m)
    START, GAIN, STEP = 2.0, 0.8, 4.0  # 2도 넘게 벗어나면 0.8배씩, 한 번에 최대 4도
    YAW, PITCH = 12.0, 8.0           # 좌우는 정면에서, 위아래는 계산한 각도에서 벗어날 수 있는 한계
    LOST, WAIT = 2.0, 0.4            # 놓쳤다고 볼 시간, 움직인 뒤 새 영상을 기다리는 시간(초)

    def __init__(self):
        self.id, self.seen, self.sent, self.home, self.error = None, -1e9, -1e9, None, None

    def active(self, now):
        return now - self.seen < self.LOST

    def pick(self, dets, car):
        """dets: [(id, 북, 동, 좌우 오차, 위아래 오차)]"""
        d = sorted((math.hypot(x[1] - car[0], x[2] - car[1]), i) for i, x in enumerate(dets))
        same = next((dets[i] for r, i in d if self.id is not None and dets[i][0] == self.id and r < self.KEEP), None)
        return same or (dets[d[0][1]] if d and d[0][0] < self.GATE else None)

    def step(self, now, stamp, dets, car, yaw, pitch, aim):
        """움직일 (좌우, 위아래) 각도, 움직이지 않으면 None"""
        t = self.pick(dets, car)
        if t is None:
            return None
        self.id, self.seen, self.error = t[0], now, (t[3], t[4])
        if stamp < self.sent + self.WAIT or math.hypot(*self.error) < self.START:
            return None
        dy, dp = (max(-self.STEP, min(self.STEP, self.GAIN * v)) for v in self.error)
        dy = max(-self.YAW, min(self.YAW, yaw + dy)) - yaw if abs(yaw) <= self.YAW else 0.0
        dp = max(aim - self.PITCH, min(aim + self.PITCH, pitch + dp)) - pitch
        dp = max(-10.0, min(10.0, dp))
        if max(abs(dy), abs(dp)) < 0.3:
            return None  # 한계에 닿음
        if self.home is None:
            self.home = yaw
        self.sent = now
        return dy, dp

    def back(self, now, yaw):
        """놓쳤거나 원형 비행이 끝나면 좌우를 원래 자리로"""
        self.id = self.error = None
        if self.home is None or now < self.sent + 1.0:
            return None
        d = self.home - yaw
        if abs(d) < 1.0:
            self.home = None
            return None
        self.sent = now
        return max(-10.0, min(10.0, d)), 0.0


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import String
    from px4_msgs import msg as px4

    TOPICS = {'vehicle_status': 'VehicleStatus', 'battery_status': 'BatteryStatus', 'vehicle_gps_position': 'SensorGps',
              'vehicle_local_position': 'VehicleLocalPosition', 'vehicle_land_detected': 'VehicleLandDetected',
              'manual_control_setpoint': 'ManualControlSetpoint', 'home_position': 'HomePosition',
              'vehicle_command_ack': 'VehicleCommandAck'}

    class TargetMission(Node):
        def __init__(self):
            super().__init__('target_mission')
            defaults = {'enable_commands': False, 'allow_follow': False, 'rc_approve': True, 'auto_pause': True, 'auto_aim': True, 'auto_center': True, 'target_height': 0.75, 'min_depression': 25.0,
                        'mount_yaw': 0.0, 'mount_pitch': 0.0, 'mount_roll': 0.0, 'max_lag': 0.2, 'min_samples': 20, 'max_spread': 2.0, 'orbit_file': 'none',
                        'camera_info_topic': '/camera/camera/color/camera_info',
                        **{k: float(v) for k, v in vars(Config()).items()}}
            for k, v in defaults.items():
                self.declare_parameter(k, v)
            self.p = p = lambda k: self.get_parameter(k).value
            self.logic = MissionLogic(Config(**{k: p(k) for k in vars(Config())}))
            self.load_orbit()
            # 웹에서 켜고 끄는 기능. 따라가기는 allow_follow=true로 실행했을 때만 켤 수 있음 (시뮬레이션 전용 잠금)
            self.on = {'detect': True, 'orbit': p('enable_commands'), 'follow': False, 'pause': p('auto_pause'), 'aim': p('auto_aim'), 'center': p('auto_center')}
            self.aim, self.gimbal_seen = GimbalAim(), -1e9
            self.center, self.frames, self.gimbal_yaw = OrbitCenter(), deque(maxlen=30), None
            self.mover, self.gimbal_on = MovingTarget(accel=2.5), False
            self.est = Estimator(p('min_samples'), p('max_spread'))
            self.drone, self.gimbal = History(angles=(3,)), History(angles=(0,))
            self.last, self.seen, self.subs_px4 = {}, {}, {}
            self.cam_msg = self.camera = None
            self.ground_z = None
            self.lag = 99.0
            self.why = ''
            self.pending = deque(maxlen=30)
            self.target_id = None
            self.live = None
            self.aux_low = False
            self.reply = None
            self.qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
            self.cmd_pub = self.create_publisher(px4.VehicleCommand, '/fmu/in/vehicle_command', self.qos)
            self.mode_pub = self.create_publisher(px4.OffboardControlMode, '/fmu/in/offboard_control_mode', self.qos)
            self.sp_pub = self.create_publisher(px4.TrajectorySetpoint, '/fmu/in/trajectory_setpoint', self.qos)
            self.status_pub = self.create_publisher(String, '/target_mission/status', 10)
            self.gimbal_pub = self.create_publisher(String, '/person_tracker/manual_cmd', 10)
            self.create_subscription(CameraInfo, p('camera_info_topic'), lambda m: setattr(self, 'cam_msg', m), qos_profile_sensor_data)
            self.create_subscription(String, '/person_tracker/tracks', self.tracks_cb, 10)
            self.create_subscription(String, '/person_tracker/gimbal_pose', self.gimbal_cb, 10)
            self.create_subscription(String, '/target_mission/cmd', self.user_cb, 10)
            self.create_timer(1.0, self.discover)
            self.create_timer(0.1, self.tick)
            self.create_timer(0.5, self.publish)
            self.get_logger().info('임무 노드 시작: 드론 명령 ' + ('켜짐' if p('enable_commands') else '꺼짐(좌표 계산만)'))

        def load_orbit(self):
            """지난번에 웹에서 저장한 원형 비행 설정 (없거나 잘못됐으면 기본값)"""
            f = self.p('orbit_file')
            if f == 'none':
                return
            try:
                with open(f) as h:
                    ok, text = self.logic.set_orbit(json.load(h))
                self.get_logger().info(('저장된 원형 비행 ' if ok else '저장된 설정을 쓰지 않음: ') + text)
            except FileNotFoundError:
                pass
            except (OSError, ValueError) as exc:
                self.get_logger().warning(f'원형 비행 설정을 읽지 못해 기본값 사용: {exc}')

        def save_orbit(self, d):
            f = self.p('orbit_file')
            if f == 'none':
                return ''
            try:
                with open(f + '.tmp', 'w') as h:
                    json.dump({k: d[k] for k in ('radius', 'speed', 'laps', 'clockwise')}, h)
                os.replace(f + '.tmp', f)
                return ''
            except OSError:
                return ' (파일 저장 실패: 다시 켜면 이전 값으로 돌아가요)'

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # ----- 드론 토픽 (펌웨어별 _v1 접미사 자동 처리) -----
        def discover(self):
            names = [t for t, _ in self.get_topic_names_and_types() if t.startswith('/fmu/out/')]
            for key, cls in TOPICS.items():
                if key in self.subs_px4:
                    continue
                topic = next((t for t in names if t[9:] == key or t[9:].rsplit('_v', 1)[0] == key), None)
                if topic:
                    self.subs_px4[key] = self.create_subscription(getattr(px4, cls), topic, lambda m, k=key: self.px4_cb(k, m), self.qos)

        def px4_cb(self, key, m):
            self.last[key], self.seen[key] = m, self.now()
            if key == 'vehicle_local_position' and m.z_valid:
                self.lag = self.now() - m.timestamp_sample * 1e-6
                self.drone.add(m.timestamp_sample * 1e-6, (m.x, m.y, m.z, math.degrees(m.heading)))
                land = self.get('vehicle_land_detected', 5)
                if land and land.landed:
                    self.ground_z = m.z  # 착지 중 높이를 지면으로 (비행 중에는 고정)
            elif key == 'vehicle_command_ack':
                self.logic.ack(m.command, m.result in (0, 5), self.now())  # 0 수락, 5 진행 중
            elif key == 'manual_control_setpoint':
                self.rc_switch(m)

        def get(self, key, age=1.5):
            return self.last.get(key) if self.now() - self.seen.get(key, -1e9) < age else None

        def telemetry(self):
            st, lp, bat = self.get('vehicle_status'), self.get('vehicle_local_position', 1.0), self.get('battery_status', 4)
            gps, rc = self.get('vehicle_gps_position'), self.get('manual_control_setpoint')
            t = Telemetry(fresh=bool(st and lp))
            if st:
                t.nav, t.armed, t.failsafe = st.nav_state, st.arming_state == 2, bool(st.failsafe)
            if lp:
                t.pos, t.pos_ok = (lp.x, lp.y, lp.z), bool(lp.xy_valid and lp.z_valid and lp.xy_global)
                t.vel, t.heading = (lp.vx, lp.vy), math.degrees(lp.heading)
                t.heading_ok = bool(lp.heading_good_for_control)
                t.height = self.ground() - lp.z if self.ground() is not None else 0.0
            t.gimbal_on = self.gimbal_on
            t.battery = bat.remaining * 100 if bat else 0.0
            t.gps_fix = gps.fix_type if gps else 0
            t.rc_ok = bool(rc and rc.valid)
            t.time_ok = -0.05 < self.lag < self.p('max_lag')
            return t

        def ground(self):
            """지면의 NED z: 착지 중에 잰 값, 없으면(비행 중 노드 재시작) 드론의 홈 위치"""
            if self.ground_z is not None:
                return self.ground_z
            h, lp = self.last.get('home_position'), self.last.get('vehicle_local_position')
            if h and h.valid_lpos and math.isfinite(h.z):
                return h.z
            if h and h.valid_alt and lp and lp.z_global:
                return lp.ref_alt - h.alt  # 홈의 해발고도 → NED z
            return None

        # ----- 좌표 계산 -----
        def gimbal_cb(self, msg):
            d = json.loads(msg.data)
            self.gimbal.add(d['t'], (d['yaw'], d['pitch'], d['roll']))
            self.gimbal_seen, self.gimbal_pitch = self.now(), d['pitch']
            self.gimbal_yaw = wrap180(d['yaw'])

        def tracks_cb(self, msg):
            d = json.loads(msg.data)
            self.gimbal_on = bool(d.get('gimbal_enabled'))
            if self.logic.state == 'ORBIT' and 'stamp' in d:
                self.frames.append((d['stamp'], [(t['id'], t['cx'], t['cy']) for t in d['tracks']], d.get('rotated', False)))
            if not self.on['detect']:
                self.live = None
                return
            if d.get('target_visible') and d.get('confirmed') and 'stamp' in d:
                t = next((t for t in d['tracks'] if t['id'] == d['target_id']), None)
                if t:
                    self.pending.append((d['stamp'], t['id'], t['cx'], t['cy'], d.get('rotated', False), t.get('label', '')))

        def process(self):
            """촬영 시각의 드론·짐벌 값이 모두 도착한 검출부터 계산"""
            m, lp = self.cam_msg, self.last.get('vehicle_local_position')
            while self.pending:
                stamp, tid, u, v, rotated, label = self.pending[0]
                newest = min(self.drone.t[-1] if self.drone.t else 0, self.gimbal.t[-1] if self.gimbal.t else 0)
                if newest < stamp and self.now() - stamp < 1.0:
                    return  # 촬영 시각 이후의 드론·짐벌 값이 도착할 때까지 최대 1초 대기
                self.pending.popleft()
                drone, gim, gz = self.drone.at(stamp), self.gimbal.at(stamp), self.ground()
                self.why = next((w for ok, w in ((m, '카메라 정보 없음'), (lp and drone, '드론 위치 없음'), (gim, '짐벌 각도 없음'),
                                                 (gz is not None, '지면 높이 모름'), (lp and lp.xy_global, 'GPS 위치 없음'),
                                                 (lp and lp.heading_good_for_control, '드론 방향 불확실')) if not ok), '')
                if self.why:
                    continue
                if self.camera is None or self.camera.rot != rotated:
                    self.camera = Camera(m.k, m.d, m.width, m.height, rotated)
                r = locate(self.camera, u, v, drone[:3], drone[3], gim, gz, self.p('target_height'),
                           (self.p('mount_yaw'), self.p('mount_pitch'), self.p('mount_roll')), self.p('min_depression'))
                if r is None:
                    self.why = '카메라가 너무 수평이거나 고도가 낮음'
                    continue
                if tid != self.target_id:
                    self.target_id = tid
                    self.est.reset()
                self.est.add(r[0], r[1])
                self.mover.add(stamp, r[0], r[1])
                k = self.mover.at(stamp)
                if k:
                    self.logic.moving = Moving(tid, *k, self.mover.count, self.mover.t)
                n, e, spread, cnt, ok = self.est.result()
                lat, lon = to_latlon(n, e, lp.ref_lat, lp.ref_lon)
                self.live = {'id': tid, 'label': label, 'lat': lat, 'lon': lon, 'spread': spread, 'samples': cnt, 'ok': ok,
                             'distance': math.hypot(r[0]-drone[0], r[1]-drone[1]), 'depression': r[2], 't': stamp}
                if ok:
                    self.logic.offer(Candidate(tid, n, e, lat, lon, spread, cnt, self.now()))

        def center_car(self, now, tel):
            """원형 비행 중이면 승인한 차량이 화면 중앙에 오도록 짐벌을 움직일 각도"""
            c, m, gz = self.logic.candidate, self.cam_msg, self.ground()
            if not (self.on['center'] and self.logic.state == 'ORBIT' and c and not c.manual and tel.fresh and tel.armed and m and gz is not None):
                self.frames.clear()
                return self.center.back(now, self.gimbal_yaw)
            newest = min(self.drone.t[-1] if self.drone.t else 0, self.gimbal.t[-1] if self.gimbal.t else 0)
            ready = [f for f in self.frames if f[0] <= newest]
            if ready:
                while self.frames and self.frames[0][0] <= newest:
                    self.frames.popleft()
                stamp, tracks, rotated = ready[-1]
                drone, gim = self.drone.at(stamp), self.gimbal.at(stamp)
                if drone and gim:
                    if self.camera is None or self.camera.rot != rotated:
                        self.camera = Camera(m.k, m.d, m.width, m.height, rotated)
                    dets = []
                    for tid, u, v in tracks:
                        r = locate(self.camera, u, v, drone[:3], drone[3], gim, gz, self.p('target_height'),
                                   (self.p('mount_yaw'), self.p('mount_pitch'), self.p('mount_roll')), 15.0)
                        if r:
                            _, x, y = self.camera.ray(u, v)  # 화면 중앙에서 벗어난 각도
                            dets.append((tid, r[0], r[1], math.degrees(math.atan(x / max(.3, math.cos(math.radians(gim[1]))))), -math.degrees(math.atan(y))))
                    return self.center.step(now, stamp, dets, (c.n, c.e), self.gimbal_yaw, self.gimbal_pitch, aim_pitch(tel.height, self.logic.cfg.radius))
            return None if self.center.active(now) else self.center.back(now, self.gimbal_yaw)

        def nudge(self, yaw, pitch):
            m = String()
            m.data = json.dumps({'cmd': 'nudge', 'yaw': yaw, 'pitch': pitch})
            self.gimbal_pub.publish(m)

        # ----- 사람의 승인 -----
        def user_cb(self, msg):
            d = json.loads(msg.data)
            a, now, tel = d.get('action'), self.now(), self.telemetry()
            if a == 'feature':
                ok, text = self.feature(d.get('name'), bool(d.get('on')), now)
            elif a == 'stop':
                ok, text = self.logic.stop(now, tel=tel)
            elif a == 'point':
                ok, text = self.set_point(d.get('point'), now, tel)
            elif a == 'orbit_set':
                ok, text = self.logic.set_orbit(d.get('orbit'))
                if ok:
                    text += self.save_orbit(d['orbit'])
            elif a == 'follow':
                ok, text = self.logic.follow(now, tel) if self.on['follow'] else (False, '「차량 따라가기」 기능을 먼저 켜세요')
            elif a == 'approve' and not self.on['orbit']:
                ok, text = False, '「원형 비행」 기능을 먼저 켜세요'
            elif a == 'approve':
                ok, text = self.logic.approve(d.get('id'), now, tel)
            elif a == 'resume':
                ok, text = self.logic.resume(now, tel)
            elif a == 'dismiss':
                ok, text = self.logic.dismiss(now)
            else:
                return
            self.reply = {'nonce': d.get('nonce'), 'ok': ok, 'text': text}
            self.get_logger().info(f'{a}: {text}')
            self.publish()

        def set_point(self, d, now, tel):
            lp, v = self.get('vehicle_local_position', 1.0), [d.get(k) for k in ('lat', 'lon')] if isinstance(d, dict) else [None]
            if any(type(x) not in (int, float) or not math.isfinite(x) for x in v) or abs(v[0]) > 85 or abs(v[1]) > 180:
                return False, '좌표를 「위도, 경도」로 입력하세요'
            if not lp or not lp.xy_global:
                return False, '드론의 GPS 위치가 잡힌 뒤에 정할 수 있습니다'
            return self.logic.set_point(*v, *to_ne(*v, lp.ref_lat, lp.ref_lon), now, tel)

        def feature(self, name, on, now):
            """기능 켜기/끄기. 비행 중에 끄면 먼저 그 자리에 멈춤"""
            if name not in self.on:
                return False, '알 수 없는 기능입니다'
            label = {'detect': '차량 좌표 계산', 'orbit': '원형 비행', 'follow': '차량 따라가기', 'pause': '발견하면 멈춤', 'aim': '짐벌 각도 자동', 'center': '차량 중앙 맞추기'}[name]
            if on and name == 'follow' and not self.p('allow_follow'):
                return False, '차량 따라가기는 아직 시뮬레이션 전용이라 잠겨 있습니다'
            if not on and name == 'detect' and self.logic.paused:
                return False, '드론이 멈춰서 기다리는 중입니다. 승인하거나 무시한 뒤 끄세요'
            if on and name not in ('detect', 'pause', 'aim', 'center') and not self.on['detect']:
                return False, '「차량 좌표 계산」을 먼저 켜세요'
            g, text = self.logic, f'{label} ' + ('켰습니다' if on else '껐습니다')
            if not on and g.flying and (name == 'detect' or name == ('follow' if g._mode == OFFBOARD else 'orbit')):
                g.stop(now, f'{label} 끔')
                text += ' · 드론을 그 자리에 멈춥니다'
            self.on[name] = on
            if name == 'detect' and not on:
                self.on['orbit'] = self.on['follow'] = False  # 좌표가 없으면 쓸 수 없음
                self.pending.clear()
                self.est.reset()
                self.mover.reset()
                g.moving = None
                if g.state == 'CANDIDATE':
                    g.candidate, g.state, g.note = None, 'SEARCH', ''
            return True, text

        def rc_switch(self, m):
            """조종기 aux1: 후보가 뜬 뒤 낮음 → 높음으로 올리면 승인"""
            if not self.p('rc_approve') or not m.valid or not math.isfinite(m.aux1):
                return
            if self.logic.state != 'CANDIDATE':
                self.aux_low = False
            elif m.aux1 < -0.5:
                self.aux_low = True
            elif m.aux1 > 0.5 and self.aux_low:
                self.aux_low = False
                if self.on['orbit']:
                    ok, text = self.logic.approve(self.logic.candidate.id, self.now(), self.telemetry())
                    self.get_logger().info(f'조종기 승인: {text}')

        # ----- 주기 처리 -----
        def tick(self):
            self.process()
            c, lp = self.logic.candidate, self.get('vehicle_local_position', 1.0)
            if c and c.manual and self.logic.state == 'CANDIDATE' and lp and lp.xy_global:
                c.n, c.e = to_ne(c.lat, c.lon, lp.ref_lat, lp.ref_lon)  # 기준점이 바뀌어도 같은 위경도를 유지
            before, now, tel = self.logic.state, self.now(), self.telemetry()
            self.logic.auto_pause = self.on['pause'] and self.on['orbit']  # 비행 명령이 꺼져 있으면 멈추지도 않음
            for command, params in self.logic.step(now, tel):
                self.send(command, params)
            # 차량 중앙 맞추기: 원형 비행 중에는 화면을 보고, 놓치면 아래의 계산한 각도로 돌아감
            seen = now - self.gimbal_seen < 1 and not self.gimbal_on
            move = self.center_car(now, tel) if seen else None
            if move:
                self.nudge(*move)
            # 짐벌 각도 자동: 떠 있고, 카메라 자동 추적이 꺼져 있고, 짐벌 각도가 들어올 때만
            dp = self.aim.step(now, self.on['aim'] and tel.fresh and tel.armed and not self.gimbal_on and not self.center.active(now), tel.height, self.logic.cfg.radius,
                               self.gimbal_pitch if now - self.gimbal_seen < 1 else None)
            if dp is not None:
                self.nudge(0.0, dp)
            sp = self.logic.setpoint(now, tel)
            if sp:
                self.send_setpoint(sp)
            if self.logic.state != before:
                self.get_logger().info(f'{before} → {self.logic.state}: {self.logic.note}')

        def send(self, command, params):
            if not (self.on['orbit'] or self.on['follow'] or self.logic.flying or self.logic.state == 'ABORT'):
                return
            m = px4.VehicleCommand()
            m.timestamp = int(self.now() * 1e6)
            m.command = command
            for i, v in enumerate(params, 1):
                setattr(m, f'param{i}', float(v))
            m.target_system = m.target_component = m.source_system = 1
            m.source_component = 191
            m.from_external = True
            self.cmd_pub.publish(m)
            self.get_logger().info(f'드론 명령 {command}: {[round(v, 6) for v in params]}')

        def send_setpoint(self, sp):
            """Offboard: 수평은 속도, 높이는 위치로 지시"""
            nan, t = float('nan'), int(self.now() * 1e6)
            c = px4.OffboardControlMode()
            c.timestamp, c.position, c.velocity = t, True, True
            s = px4.TrajectorySetpoint()
            s.timestamp, s.position, s.velocity = t, [nan, nan, float(sp[2])], [float(sp[0]), float(sp[1]), nan]
            s.acceleration, s.jerk, s.yaw, s.yawspeed = [nan]*3, [nan]*3, math.radians(sp[3]), nan
            self.mode_pub.publish(c)
            self.sp_pub.publish(s)

        def publish(self):
            g, tel, c = self.logic, self.telemetry(), self.logic.candidate
            live = self.live if self.live and self.now() - self.live['t'] < 2 else None
            d = {'state': g.state, 'paused': g.paused, 'aim': {'target': self.aim.target, 'text': self.aim.text},
                 'center': {'on': self.center.active(self.now()), 'id': self.center.id, 'error': self.center.error}, 'note': g.note, 'commands': self.on['orbit'], 'features': {**self.on, 'follow_locked': not self.p('allow_follow')}, 'live': live, 'reply': self.reply,
                 'height': round(tel.height, 1), 'pos': [round(v, 2) for v in tel.pos], 'swept': round(abs(g.swept)), 'radius': g.cfg.radius,
                 'orbit': {'radius': g.cfg.radius, 'speed': g.cfg.speed, 'laps': int(g.cfg.laps), 'clockwise': bool(g.cfg.clockwise),
                           'seconds': round(g.cfg.orbit_seconds), 'locked': g.flying},
                 'why': self.why if self.pending or live is None else '', 'can_resume': tel.fresh and tel.nav == ORBIT, 'candidate': None}
            lp = self.get('vehicle_local_position', 1.0)
            d['here'] = dict(zip(('lat', 'lon'), to_latlon(lp.x, lp.y, lp.ref_lat, lp.ref_lon))) if lp and lp.xy_global else None
            m = g.moving
            d['can_stop'] = g.can_stop(tel)
            d['can_resume'] = d['can_resume'] or (g.state == 'FOLLOW' and g._from == MISSION)
            d['moving'] = None
            if m and self.now() - m.t < 5:
                d['moving'] = {'id': m.id, 'n': m.n, 'e': m.e, 'speed': m.speed, 'course': math.degrees(math.atan2(m.ve, m.vn)) % 360,
                               'distance': math.hypot(m.n-tel.pos[0], m.e-tel.pos[1]), 'sigma': m.sigma, 'keep': g.cfg.follow_distance,
                               'blockers': g.follow_blockers(self.now(), tel) if not g.flying else []}
            if c:
                d['candidate'] = {'id': c.id, 'manual': c.manual, 'n': c.n, 'e': c.e, 'lat': c.lat, 'lon': c.lon, 'spread': c.spread, 'samples': c.samples,
                                  'distance': math.hypot(c.n-tel.pos[0], c.e-tel.pos[1]),
                                  'expires': None if c.manual or g.paused else max(0, g.cfg.candidate_ttl - (self.now() - c.seen)),
                                  'blockers': g.blockers(tel) if g.state == 'CANDIDATE' else []}
            out = String()
            out.data = json.dumps(clean(d))
            self.status_pub.publish(out)

    rclpy.init()
    node = TargetMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def clean(v):
    """JSON에 넣을 수 없는 NaN·무한대를 null로"""
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, dict):
        return {k: clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    return v


if __name__ == '__main__':
    main()
