"""SITL 시나리오: python sitl_scenario.py normal|orbitset|takeover|link|kill|aux (ROS_DOMAIN_ID는 0이 아니어야 함)"""
import json, math, os, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus
assert os.environ.get('ROS_DOMAIN_ID', '0') != '0'
CAR = (45.0, 14.0); kind = sys.argv[1]; NAV = {3: 'Mission', 4: 'Hold', 5: 'Return', 14: 'Offboard', 21: 'Orbit', 2: 'Position', 17: 'Takeoff', 18: 'Land'}
rclpy.init(); n = Node('sitl_scenario'); S = {}; P = {}; V = {}; R = []; t0 = time.time()
q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
def log(*a):
    t = ' '.join(str(x) for x in a); E.append([round(time.time()-t0, 1), P.get('n'), P.get('e'), t]) if 'E' in globals() else None
    print(f'[{time.time()-t0:5.1f}s]', t, flush=True)
def st(m):
    if V.get('nav') != m.nav_state: log('드론 모드:', NAV.get(m.nav_state, m.nav_state))
    V.update(nav=m.nav_state, armed=m.arming_state == 2)
def nose(m, n0, e0):
    """기수와 목표 방향의 차이(도)"""
    return (math.degrees(math.atan2(e0-m.y, n0-m.x)-m.heading)+540) % 360-180
def lp(m):
    P.update(n=m.x, e=m.y, z=m.z, h=math.degrees(m.heading))
    if V.get('nav') == 14 and 'p' in CARS: F.append((time.time(), math.hypot(m.x-CARS['p'][0], m.y-CARS['p'][1]), abs(nose(m, *CARS['p'])), math.hypot(m.vx, m.vy), m.z, math.hypot(m.ax, m.ay)))
    if V.get('nav') == 21 and S.get('state') == 'ORBIT' and 'cn' in P: R.append((math.hypot(m.x-P['cn'], m.y-P['ce']), S.get('swept', 0), m.z, nose(m, P['cn'], P['ce']), nose(m, *CAR)))
def ms(m):
    d = json.loads(m.data)
    if d['state'] != S.get('state'): log('임무 노드:', S.get('state'), '→', d['state'], '|', d['note'])
    S.update(d)
    if d['candidate']: P.update(cn=d['candidate']['n'], ce=d['candidate']['e']); S['last'] = d['candidate']
CARS = {}; F = []
def car(m): CARS['p'] = json.loads(m.data)
subs = []
def find():
    if subs: return
    names = [t for t, _ in n.get_topic_names_and_types()]; f = lambda k: next((t for t in names if t.startswith('/fmu/out/'+k) and not 'setpoint' in t), None)
    if f('vehicle_status') and f('vehicle_local_position'):
        subs.extend([n.create_subscription(VehicleStatus, f('vehicle_status'), st, q), n.create_subscription(VehicleLocalPosition, f('vehicle_local_position'), lp, q)])
n.create_timer(1., find); n.create_subscription(String, '/target_mission/status', ms, 10); n.create_subscription(String, '/fake/car', car, 10)
T = []; E = []  # 0.2초 간격 궤적, 사건
def rec():
    if 'n' in P and V.get('armed'): T.append([round(time.time()-t0, 1), round(P['n'], 2), round(P['e'], 2), round(-P['z'], 2), V.get('nav'), S.get('state'), S.get('swept', 0), round(P['h'], 1), *[round(v, 2) for v in CARS.get('p', CAR)]])
def save(result):
    c = S.get('last') or {}
    json.dump({'kind': kind, 'result': result, 'car': CAR, 'candidate': c, 'radius': S.get('radius'), 'track': T, 'events': E}, open(f'/tmp/sitl_{kind}.json', 'w'), ensure_ascii=False)
n.create_timer(.2, rec)
cmd = n.create_publisher(String, '/target_mission/cmd', 10); fc = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', q)
def wait(cond, sec, what):
    e = time.time()+sec
    while time.time() < e:
        rclpy.spin_once(n, timeout_sec=.05)
        if cond(): return
        if T and not V.get('armed'): break  # 시동이 꺼졌으면 더 기다리지 않음
    log('실패: 시간 초과 -', what, '| 상태', S.get('state'), S.get('note'), V, S.get('live'), S.get('candidate')); save('실패'); sys.exit(1)
def user(a, **k): cmd.publish(String(data=json.dumps({**k, 'action': a, 'id': (S.get('candidate') or {}).get('id'), 'nonce': a})))
def spin(s):
    e = time.time()+s
    while time.time() < e: rclpy.spin_once(n, timeout_sec=.05)
wait(lambda: V.get('armed') and V.get('nav') == 3, 90, '이륙·임무 시작'); log('비행 시작')
if kind.startswith('follow'):
    user('follow'); spin(1); assert V['nav'] == 3 and '켜세요' in S['reply']['text'], '기능을 켜기 전에 승인이 됨'
    user('feature', name='follow', on=True); wait(lambda: S['features']['follow'], 5, '따라가기 켜기')
    wait(lambda: S.get('moving') and S['moving']['speed'] > 1.2 and not S['moving']['blockers'], 90, '움직이는 차량')
    m = S['moving']; log(f"차량 위치 오차 {math.hypot(m['n']-CARS['p'][0], m['e']-CARS['p'][1]):.2f} m, 속도 {m['speed']:.1f} m/s, 거리 {m['distance']:.0f} m"); user('follow')
    wait(lambda: S.get('state') == 'FOLLOW' and V['nav'] == 14, 10, '따라가기 시작'); t1 = time.time()
    if kind == 'follow':
        spin(34); assert V['nav'] == 14 and S['state'] == 'FOLLOW', S['note']; on = [f for f in F if f[0] > t1+6]
        q95 = lambda k: sorted(f[k] for f in on)[int(.95*len(on))]
        log(f'차량과 거리 {min(f[1] for f in on):.1f}~{max(f[1] for f in on):.1f} m (목표 10), 기수 오차 95% {q95(2):.0f}도, 최고 속도 {max(f[3] for f in F):.1f} m/s, 높이 변화 {max(f[4] for f in F)-min(f[4] for f in F):.1f} m')
        assert min(f[1] for f in F) > 5 and max(f[1] for f in on) < 20 and max(f[3] for f in F) < 6.5
        user('resume'); wait(lambda: S['state'] in ('SEARCH', 'CANDIDATE') and V['nav'] == 3, 8, '임무 복귀'); spin(4); assert V['nav'] == 3; log('통과: 따라간 뒤 임무로 복귀')
    if kind == 'followlost':
        wait(lambda: S['state'] == 'ABORT', 25, '놓침 감지'); spin(3); assert V['nav'] == 4 and '놓쳤' in S['note'], S['note']; log('통과:', S['note'], '→ Hold')
    if kind == 'followtake':
        spin(6); m = VehicleCommand(); m.timestamp = int(time.time()*1e6); m.command = 100001; m.param1 = 2.; m.target_system = m.target_component = m.source_system = 1; m.from_external = True; fc.publish(m)
        wait(lambda: S['state'] == 'ABORT', 5, '중단'); spin(8); assert V['nav'] == 2; log('통과: 조종사 모드(Position) 유지')
    if kind == 'followkill':
        spin(6); subprocess.run(['pkill', '-KILL', '-f', '^.venv/bin/python -m rs4_person_tracker.target_mission .*sitl']); log('임무 노드 강제 종료'); spin(8)
        assert V['nav'] != 14; log('통과: 라즈베리파이가 멈추면 드론 모드 →', NAV.get(V['nav'], V['nav']), f'최종 속도 {math.hypot(T[-1][1]-T[-6][1], T[-1][2]-T[-6][2])/(T[-1][0]-T[-6][0]):.1f} m/s')
    save('통과'); sys.exit(0)
if kind == 'point':
    wait(lambda: S.get('here'), 20, '드론 위경도'); h, PT = S['here'], (30.0, -8.0); at = lambda dn, de: {'lat': h['lat']+math.degrees(dn/6371000), 'lon': h['lon']+math.degrees(de/6371000/math.cos(math.radians(h['lat'])))}
    p0 = dict(P); user('point', point=at(3000, 0)); spin(1); assert not S['reply']['ok'] and S['state'] == 'SEARCH'; log('먼 좌표 거부:', S['reply']['text'])
    h = S['here']; p0 = S['pos']; user('point', point=at(PT[0]-p0[0], PT[1]-p0[1])); wait(lambda: S['candidate'] and S['candidate']['manual'], 3, '연습 지점'); CAR = PT; log(S['reply']['text'])
    spin(12); assert S['candidate']['manual'] and V['nav'] == 3, '차량으로 바뀌었거나 승인 전에 움직임'
wait(lambda: S.get('state') == 'CANDIDATE' and not S['candidate']['blockers'], 90, '차량 후보'); c = S['candidate']
err = math.hypot(c['n']-CAR[0], c['e']-CAR[1]); log(f"후보 좌표 오차 {err:.2f} m, 퍼짐 {c['spread']:.2f} m, 거리 {c['distance']:.0f} m")
if kind.startswith('pause'):
    assert S['paused'] == 'on' and V['nav'] == 4; log('차량을 발견해 멈춤 · 만료:', c['expires']); T0 = len(T); spin(20); w = T[T0:]; far = [(round(a[0]-w[0][0]), round(math.hypot(a[1]-w[0][1], a[2]-w[0][2]), 1)) for a in w[::10]]
    end = [a for a in w if a[0] > w[-1][0]-6]; drift = max(math.hypot(a[1]-end[0][1], a[2]-end[0][2]) for a in end)
    log('멈춤 뒤 (초, 이동 m):', far); log(f"마지막 6초 움직임 {drift:.2f} m, 차량까지 {S['candidate']['distance']:.0f} m"); assert V['nav'] == 4 and S['state'] == 'CANDIDATE' and drift < 1 and max(f[1] for f in far) < 7  # 멈춘 뒤 명령 지점으로 천천히 되돌아오는 움직임은 정상
    if kind == 'pausedismiss':
        user('dismiss'); wait(lambda: S['state'] == 'SEARCH' and V['nav'] == 3, 6, '무시 뒤 임무 복귀'); p0 = dict(P); spin(12); assert V['nav'] == 3 and S['state'] == 'SEARCH' and math.hypot(P['n']-p0['n'], P['e']-p0['e']) > 5
        log('통과: 무시하면 임무를 이어가고 같은 차량에서 다시 멈추지 않음'); save('통과'); sys.exit(0)
else:
    spin(2); assert V['nav'] == 3, '승인 전에 모드가 바뀜'
if kind == 'orbitset':
    user('orbit_set', orbit={'radius': 5, 'speed': 3, 'laps': 1, 'clockwise': True}); spin(1); assert not S['reply']['ok'] and S['radius'] == 5; log('잘못된 설정 거부:', S['reply']['text'])
    user('orbit_set', orbit={'radius': 10, 'speed': 2, 'laps': 2, 'clockwise': False}); wait(lambda: S['orbit']['radius'] == 10, 3, '설정 변경'); log(S['reply']['text'])
if kind == 'aux': subprocess.run(['true']); log('조종기 스위치 대기')
else: user('approve')
wait(lambda: S.get('state') == 'ORBIT' and V['nav'] == 21, 40 if kind == 'aux' else 10, '원형 비행 시작')
if kind == 'orbitset': user('orbit_set', orbit={'radius': 15, 'speed': 2, 'laps': 1, 'clockwise': True}); spin(1); assert not S['reply']['ok'] and S['radius'] == 10; log('비행 중 변경 거부:', S['reply']['text'])
if kind in ('normal', 'aux', 'orbitset', 'point', 'pause'):
    wait(lambda: S.get('state') == 'SEARCH' or kind == 'point' and S.get('state') == 'CANDIDATE' and V['nav'] == 3, 150, '한 바퀴·복귀'); on = [r for r in R if r[1] > 5]
    log(f'실제 반경 {min(r[0] for r in on):.1f}~{max(r[0] for r in on):.1f} m, 높이 변화 {max(r[2] for r in on)-min(r[2] for r in on):.1f} m')
    for k, w in ((3, '계산한 중심'), (4, '실제 차량')):
        a = sorted(abs(r[k]) for r in on); log(f'기수와 {w} 방향 차이: 평균 {sum(a)/len(a):.1f}도, 95% {a[int(.95*len(a))]:.1f}도, 최대 {a[-1]:.1f}도')
    if kind == 'orbitset':
        save('측정'); w = max(on, key=lambda r: abs(r[0]-10)); y = max(on, key=lambda r: abs(r[3])); log(f'반경이 가장 벗어난 때: {w[0]:.1f} m, 돈 각도 {w[1]}도 / 기수가 가장 벗어난 때: {y[3]:.0f}도, 돈 각도 {y[1]}도')
        ring = [r for r in on if r[1] > 45]; log(f'진입(45도) 뒤 반경 {min(r[0] for r in ring):.1f}~{max(r[0] for r in ring):.1f} m, 기수 오차 최대 {max(abs(r[3]) for r in ring):.0f}도')
        P2 = [t for t in T if t[4] == 21 and t[5] == 'ORBIT' and t[6] > 5]; turn = sum((math.degrees(math.atan2(b[2]-P['ce'], b[1]-P['cn'])-math.atan2(a[2]-P['ce'], a[1]-P['cn']))+540) % 360-180 for a, b in zip(P2, P2[1:]))
        log(f'돈 각도 {turn:.0f}도 (반시계 = 음수, 2바퀴 = 720)'); assert turn < -650 and all(9 < r[0] < 11 for r in ring)
    assert V['nav'] == 3; spin(45 if kind == "normal" else 8); assert V["nav"] in (3, 4, 5) and err < 3; log('통과: 임무로 복귀해 비행 계속')
else:
    wait(lambda: S.get('swept', 0) > 60, 60, '원형 비행 진행')
    if kind == 'takeover':
        m = VehicleCommand(); m.timestamp = int(time.time()*1e6); m.command = 100001; m.param1 = 4.; m.target_system = m.target_component = m.source_system = 1; m.from_external = True; fc.publish(m)
        wait(lambda: S.get('state') == 'ABORT', 5, '중단'); spin(15); assert V['nav'] == 4 and S['state'] == 'ABORT'; log('통과: 조종사 모드(Hold)를 유지, 명령 없음')
    if kind == 'kill':
        subprocess.run(['pkill', '-KILL', '-f', '^.venv/bin/python -m rs4_person_tracker.target_mission .*sitl']); spin(15); log('임무 노드 강제 종료 15초 뒤 모드:', NAV.get(V['nav'], V['nav']))
        log('확인: 라즈베리파이가 멈추면 원형 비행이 계속됨' if V['nav'] == 21 else '원형 비행이 끝남')
        # 임무 노드를 비행 명령이 꺼진 상태로 다시 켜도 「드론 정지」는 들어야 함
        S.clear(); subprocess.Popen(['bash', 'start-mission.sh', '--ros-args', '-r', '__node:=sitl_target_mission', '-p', 'max_lag:=0.6'], env={**os.environ, 'ORBIT_FILE': 'none', 'MOUNT': '0 0 0'}, stdout=open('/tmp/sitl/mission2.log', 'w'), stderr=subprocess.STDOUT)
        wait(lambda: S.get('can_stop'), 20, '다시 켠 뒤 정지 가능'); assert not S['commands']; log('다시 켠 임무 노드:', S['state'], '비행 명령', S['commands']); user('stop')
        wait(lambda: V['nav'] == 4 and S['state'] == 'ABORT', 6, '정지'); spin(5); assert V['nav'] == 4; log('통과: 다시 켠 뒤에도 드론 정지가 들음')
save('통과')
