"""차량 중앙 맞추기 시험: 가상 드론·짐벌·차량 2대로 발견 → 멈춤 → 승인 → 원형 비행 → 복귀를 확인
실제 드론 연결을 끄지 않아도 됨 (ROS_DOMAIN_ID가 0이 아니어야 함). PX4 시뮬레이터는 쓰지 않음"""
import json, math, os, random, sys, time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from px4_msgs import msg as px4
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rs4_person_tracker.geolocate import Camera, History, rotation, wrap180
assert os.environ.get('ROS_DOMAIN_ID', '0') != '0'
CAR, SIDE = (20.0, 4.0), (20.0, 6.8)   # 승인할 차, 바로 옆 차 (북, 동)
K = [384.46, 0., 326.97, 0., 384.07, 245.69, 0., 0., 1.]; D = [-0.0565, 0.0671, -0.00082, 0.00087, -0.0220]
R, V, H = 8.0, 2.0, 5.0
rclpy.init(); n = rclpy.create_node('center_check'); q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT); rnd = random.Random(1)
T = {'vehicle_status_v1': px4.VehicleStatus, 'vehicle_local_position_v1': px4.VehicleLocalPosition, 'vehicle_land_detected': px4.VehicleLandDetected, 'battery_status_v1': px4.BatteryStatus,
     'vehicle_gps_position': px4.SensorGps, 'manual_control_setpoint': px4.ManualControlSetpoint, 'vehicle_command_ack': px4.VehicleCommandAck}
P = {k: n.create_publisher(c, '/fmu/out/'+k, q) for k, c in T.items()}
info, tr, gp, cmd = n.create_publisher(CameraInfo, '/camera/camera/color/camera_info', 5), *[n.create_publisher(String, t, 10) for t in ('/person_tracker/tracks', '/person_tracker/gimbal_pose', '/target_mission/cmd')]
cam = Camera(K, D, 640, 480, True); S = {}; nav = [3]; g = [0., 0.]; goal = [0., 0.]; hist, poses = History(angles=(3,)), History(angles=(0,)); flow = []; moves = []; center = [None]; err = []; lost = []
def on_cmd(m):
    P['vehicle_command_ack'].publish(px4.VehicleCommandAck(timestamp=int(time.time()*1e6), command=m.command, result=0))
    if m.command == 34: nav[0] = 21; center[0] = S.get('candidate') and (S['candidate']['n'], S['candidate']['e'])
    if m.command == 100001: nav[0] = int(m.param1)
def on_status(m):
    d = json.loads(m.data); k = (d['state'], d['paused'])
    if not flow or flow[-1] != k: flow.append(k); print(f'{time.time()-t0:5.1f}초', *k, d['note'], flush=True)
    S.update(d)
def on_gimbal(m):
    d = json.loads(m.data); assert d['cmd'] == 'nudge'; moves.append((time.time()-t0, d['yaw'], d['pitch'])); goal[:] = [g[0]+d['yaw'], g[1]+d['pitch']]
n.create_subscription(px4.VehicleCommand, '/fmu/in/vehicle_command', on_cmd, q); n.create_subscription(String, '/target_mission/status', on_status, 10); n.create_subscription(String, '/person_tracker/manual_cmd', on_gimbal, 10)
pos = [0., 0., 0.]; head = 0.; t0 = last = time.time(); i = 0; asked = 0; hits = 0; ang = None; done = None; to = lambda c: math.degrees(math.atan2(c[1]-pos[1], c[0]-pos[0]))
while time.time()-t0 < 68 and not (done and time.time()-done > 4):
    now = time.time(); dt = now-last; last = now; t = now-t0; us = int(now*1e6); i += 1
    if t > 9: pos[2] = max(-H, pos[2]-1.5*dt)
    if nav[0] == 3 and pos[2] <= -H+.1: pos[0] += 1.5*dt; head = to(CAR) if ang is None else head
    if nav[0] == 21:
        c = center[0]
        if ang is None: ang = math.atan2(pos[1]-c[1], pos[0]-c[0]); rad = math.hypot(pos[1]-c[1], pos[0]-c[0]); t1 = t
        ang += V/R*dt; rad += max(-dt, min(dt, R+.8*math.sin((t-t1)*.6)-rad)); pos[0], pos[1] = c[0]+rad*math.cos(ang), c[1]+rad*math.sin(ang)  # 반경이 ±0.8 m 흔들림
        head = to(c)-5  # 기수가 5도 늦게 따라옴
    for k in (0, 1): g[k] += max(-30*dt, min(30*dt, goal[k]-g[k]))
    hist.add(now, (*pos, head))
    if i % 3 == 0: poses.add(now, tuple(g)); gp.publish(String(data=json.dumps({'t': now, 'yaw': g[0], 'pitch': g[1], 'roll': 0.})))
    P['vehicle_local_position_v1'].publish(px4.VehicleLocalPosition(timestamp=us, timestamp_sample=us, x=pos[0], y=pos[1], z=pos[2], heading=math.radians(wrap180(head)), xy_valid=True, z_valid=True, xy_global=True, z_global=True, heading_good_for_control=True, ref_lat=36.77, ref_lon=126.93))
    if i % 5 == 0:
        P['vehicle_status_v1'].publish(px4.VehicleStatus(timestamp=us, arming_state=2 if t > 8 else 1, nav_state=nav[0])); P['vehicle_land_detected'].publish(px4.VehicleLandDetected(timestamp=us, landed=pos[2] > -.1))
        P['battery_status_v1'].publish(px4.BatteryStatus(timestamp=us, remaining=.9)); P['vehicle_gps_position'].publish(px4.SensorGps(timestamp=us, fix_type=3)); P['manual_control_setpoint'].publish(px4.ManualControlSetpoint(timestamp=us, valid=True))
        info.publish(CameraInfo(width=640, height=480, k=K, d=D))
    if i % 3 == 0:
        ts = now-.13; p, a = hist.at(ts), poses.at(ts); tracks = []; hide = ang is not None and 12 < t-t1 < 16  # 4초 동안 승인한 차가 안 보임
        if p and a and p[2] < -3:
            for tid, c in ((1, SIDE), (2, CAR)):
                if tid == 2 and hide or tid == 1 and ang is None: continue
                b = rotation(p[3]+a[0], a[1], 0).T @ (np.array([*c, -.75])-np.array(p[:3])); px = cam.project(b)
                if px and 0 < px[0] < 640 and 0 < px[1] < 480: tracks.append({'id': tid, 'label': 'car', 'cx': px[0]+rnd.gauss(0, 3), 'cy': px[1]+rnd.gauss(0, 3)})
        hits = hits+1 if tracks else 0; big = tracks[0]['id'] if tracks else None  # 추적기는 옆 차를 고른 상태
        tr.publish(String(data=json.dumps({'tracks': tracks, 'target_id': big, 'target_visible': bool(tracks), 'confirmed': hits >= 3, 'gimbal_enabled': False, 'stamp': ts, 'rotated': True})))
        if nav[0] == 21 and S.get('state') == 'ORBIT':
            b = rotation(head+g[0], g[1], 0).T @ (np.array([*CAR, -.75])-np.array(pos)); e = math.degrees(math.atan2(math.hypot(b[1], b[2]), b[0])); (lost if 12 < t-t1 < 18 else err).append((t-t1, e, g[0], g[1]))
    if S.get('state') == 'CANDIDATE' and S.get('paused') == 'on' and S['candidate'] and not S['candidate']['blockers'] and now-asked > 3: asked = now; cmd.publish(String(data=json.dumps({'action': 'approve', 'id': S['candidate']['id'], 'nonce': 'x'})))
    if ang is not None and nav[0] == 3 and not done: done = now
    rclpy.spin_once(n, timeout_sec=.005); time.sleep(max(0, .03-(time.time()-now)))
e = sorted(x[1] for x in err if x[0] > 3)
print('흐름:', ' > '.join('/'.join(x for x in k if x) for k in flow)); print('막은 이유:', (S.get('candidate') or {}).get('blockers'), S.get('why'))
if e: print(f'결과: 중앙에서 벗어난 각도 평균 {sum(e)/len(e):.1f} 95% {e[int(.95*len(e))]:.1f} 최대 {e[-1]:.1f}도 | 안 보일 때 최대 {max([x[1] for x in lost] or [0]):.1f}도 | 짐벌 좌우 {min(x[2] for x in err):.1f}~{max(x[2] for x in err):.1f}, 위아래 {min(x[3] for x in err):.1f}~{max(x[3] for x in err):.1f} | 명령 {len(moves)}번')
print('끝: 드론 모드', nav[0], '짐벌 좌우', round(g[0], 1), '위아래', round(g[1], 1)); sys.exit(not (done and e))
