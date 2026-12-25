"""SITL용: 임무 업로드 → 시동 → 임무 비행. 조종기 신호(가운데)를 계속 보내 연결된 상태로 유지
시뮬레이터에만 사용. 실제 드론에 쓰지 말 것"""
import math, os, struct, sys, threading, time
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil
m = mavutil.mavlink
c = mavutil.mavlink_connection('udpin:0.0.0.0:14550', source_system=255, source_component=190)
hb = c.wait_heartbeat(timeout=60)
assert hb, '시뮬레이터 응답 없음'
c.target_system, c.target_component = 1, 1
state = {'aux': -1000, 'rc': True}
def link():
    i = 0
    while True:
        if i % 10 == 0: c.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        if state['rc']: c.mav.manual_control_send(1, 0, 0, 500, 0, 0, 0, 1 << 2, 0, 0, state['aux'])
        i += 1; time.sleep(.1)
threading.Thread(target=link, daemon=True).start()
def param(name, v, t):
    for _ in range(5):
        f = struct.unpack('f', struct.pack('i', v))[0] if t == m.MAV_PARAM_TYPE_INT32 else float(v)
        c.mav.param_set_send(1, 1, name.encode(), f, t)
        r = c.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
        if r and r.param_id == name: return
    print('파라미터 실패', name)
param('COM_RC_IN_MODE', 1, m.MAV_PARAM_TYPE_INT32)
param('COM_RCL_EXCEPT', 0, m.MAV_PARAM_TYPE_INT32)
g = None
while not g or g.fix_type < 3: g = c.recv_match(type='GPS_RAW_INT', blocking=True, timeout=30)
h = c.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=30); lat0, lon0 = h.lat/1e7, h.lon/1e7
ll = lambda n, e: (int((lat0+math.degrees(n/6371000))*1e7), int((lon0+math.degrees(e/6371000/math.cos(math.radians(lat0))))*1e7))
time.sleep(6)  # 착지 상태가 안정될 때까지
ALT = 15; F = m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
pts = [(0, 0), (90, 0), (90, 40), (0, 40), (0, 0)]
items = [(m.MAV_CMD_NAV_TAKEOFF, pts[0])] + [(m.MAV_CMD_NAV_WAYPOINT, p) for p in pts[1:]]
c.mav.mission_count_send(1, 1, len(items)+1, 0)
while True:
    r = c.recv_match(type=['MISSION_REQUEST', 'MISSION_REQUEST_INT', 'MISSION_ACK'], blocking=True, timeout=10)
    assert r, '임무 업로드 시간 초과'
    if r.get_type() == 'MISSION_ACK': print('임무 업로드', r.type); break
    if r.seq == len(items): c.mav.mission_item_int_send(1, 1, r.seq, m.MAV_FRAME_MISSION, m.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0); continue
    k, p = items[r.seq]; c.mav.mission_item_int_send(1, 1, r.seq, F, k, int(r.seq == 0), 1, 0, 2, 0, float('nan'), *ll(*p), ALT, 0)
def cmd(k, *a):
    c.mav.command_long_send(1, 1, k, 0, *(list(a)+[0]*(7-len(a))))
    while True:
        r = c.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
        if not r or r.command == k: return r.result if r else None
for _ in range(30):
    cmd(m.MAV_CMD_DO_SET_MODE, 1, 4, 4)
    if cmd(m.MAV_CMD_COMPONENT_ARM_DISARM, 1) == 0: print('시동 켜짐'); break
    time.sleep(2)
print('비행 시작', flush=True)
end = time.time() + 400
last = None
while time.time() < end:
    r = c.recv_match(type=['MISSION_CURRENT', 'STATUSTEXT', 'HEARTBEAT'], blocking=True, timeout=5)
    if not r: continue
    if r.get_type() == 'STATUSTEXT': print('PX4:', r.text, flush=True)
    if r.get_type() == 'HEARTBEAT' and r.get_srcComponent() == 1 and not r.base_mode & 128: print('시동 꺼짐, 종료'); break
    if r.get_type() == 'MISSION_CURRENT' and r.seq != last: last = r.seq; print('웨이포인트', last, flush=True)
    if os.path.exists('/tmp/sitl_aux'): state['aux'] = 1000
