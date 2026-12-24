"""SITL용 가상 추적기: 시뮬레이션 드론이 보는 가상 주차 차량의 픽셀과 짐벌 각도를 발행
실제 추적기와 같은 토픽을 쓰므로 반드시 실제 드론과 다른 ROS_DOMAIN_ID에서 실행"""
import json, math, os, random, sys
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from px4_msgs.msg import VehicleLocalPosition
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rs4_person_tracker.geolocate import Camera, History, rotation, wrap180

assert os.environ.get('ROS_DOMAIN_ID', '0') != '0', '실제 드론과 다른 ROS_DOMAIN_ID에서 실행하세요'
CAR = (45.0, 14.0)  # 차량 위치 (북, 동) m
KIND = os.environ.get('FAKE_KIND', '')  # follow*: 차량이 움직임


def make_path():
    """처음 보인 뒤 4초 정지 → 북쪽 2 m/s 14초 → 3 m/s로 90도 우회전 6초 → 동쪽 3 m/s 10초 → 정지. 0.05초 간격 위치"""
    n, e, v, a, out = *CAR, 0.0, 0.0, []
    for i in range(20*80):
        t = i*.05
        want = 0 if t < 4 or t > 34 else 2 if t < 18 else 3
        v += max(-.075, min(.075, want-v))  # 1.5 m/s² 가감속
        if 18 <= t < 24: a += 90/6*.05
        n, e = n+v*math.cos(math.radians(a))*.05, e+v*math.sin(math.radians(a))*.05; out.append((n, e))
    return out


PATH = make_path()
K = [384.46, 0., 326.97, 0., 384.07, 245.69, 0., 0., 1.]
D = [-0.0565, 0.0671, -0.00082, 0.00087, -0.0220]


class Fake(Node):
    def __init__(self):
        super().__init__('fake_tracker')
        self.cam, self.hist, self.ground, self.rnd = Camera(K, D, 640, 480, True), History(angles=(3,)), None, random.Random(3)
        # 오차: 방향 1.5도·하향각 1도 치우침 + 매번 다른 잡음, 영상 지연 0.13초
        self.bias = (1.5, 1.0)
        self.info = self.create_publisher(CameraInfo, '/camera/camera/color/camera_info', 5)
        self.tr = self.create_publisher(String, '/person_tracker/tracks', 10)
        self.gp = self.create_publisher(String, '/person_tracker/gimbal_pose', 10)
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.create_timer(1.0, self.find); self.sub = None; self.q = q
        self.create_timer(.1, self.gimbal); self.create_timer(1/12, self.frame); self.poses = History(angles=(0,)); self.hits = 0; self.t0 = None; self.follow_t = None
        self.true = self.create_publisher(String, '/fake/car', 10); self.create_subscription(String, '/target_mission/status', self.status, 10)

    def status(self, m):
        if json.loads(m.data)['state'] == 'FOLLOW' and self.follow_t is None: self.follow_t = self.hist.t[-1]

    def car(self, t):
        if not KIND.startswith('follow') or self.t0 is None: return CAR
        return PATH[max(0, min(len(PATH)-1, int((t-self.t0)/.05)))]

    def find(self):
        i = CameraInfo(); i.width, i.height, i.k, i.d = 640, 480, K, D; self.info.publish(i)
        t = next((t for t, _ in self.get_topic_names_and_types() if t.startswith('/fmu/out/vehicle_local_position')), None)
        if t and not self.sub: self.sub = self.create_subscription(VehicleLocalPosition, t, self.pos, self.q)

    def pos(self, m):
        if self.ground is None: self.ground = m.z
        self.hist.add(m.timestamp_sample*1e-6, (m.x, m.y, m.z, math.degrees(m.heading)))

    def now(self): return self.get_clock().now().nanoseconds*1e-9

    def gimbal(self):
        if not self.hist.t: return
        t = self.hist.t[-1]-.02; p = self.hist.at(t)  # 시뮬레이터 시계 기준
        if not p: return
        c = self.car(t); dn, de, dz = c[0]-p[0], c[1]-p[1], self.ground-.75-p[2]
        yaw = max(-30, min(30, wrap180(math.degrees(math.atan2(de, dn))-p[3]))); pit = max(-85, -math.degrees(math.atan2(dz, math.hypot(dn, de))))
        self.poses.add(t, (yaw, pit))
        o = String(); o.data = json.dumps({'t': t, 'yaw': yaw, 'pitch': pit, 'roll': 0.0}); self.gp.publish(o)

    def frame(self):
        if not self.hist.t: return
        t = self.hist.t[-1]-.13; p, g = self.hist.at(t), self.poses.at(t); tracks = []; car = self.car(t)
        self.true.publish(String(data=json.dumps([*self.car(self.hist.t[-1])])))
        if p and g and p[2] < self.ground-3:
            r = rotation(p[3]+g[0]+self.bias[0], g[1]+self.bias[1], 0)
            b = r.T @ (np.array([*car, self.ground-.75])-np.array(p[:3])); px = self.cam.project(b)
            if px and np.linalg.norm(b) < 45:
                u, v = (px[i]+self.rnd.gauss(0, 3) for i in (0, 1))
                if 0 < u < 640 and 0 < v < 480 and not (KIND == 'followlost' and self.follow_t and t > self.follow_t+10): tracks = [{'id': 1, 'label': 'car', 'confidence': .8, 'cx': u, 'cy': v}]
        if tracks and self.t0 is None: self.t0 = t
        self.hits = self.hits+1 if tracks else 0
        o = String(); o.data = json.dumps({'tracks': tracks, 'target_id': 1 if tracks else None, 'target_visible': bool(tracks), 'confirmed': self.hits >= 3, 'gimbal_enabled': True, 'stamp': t, 'rotated': True}); self.tr.publish(o)


rclpy.init(); rclpy.spin(Fake())
