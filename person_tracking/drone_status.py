"""PX4 드론 상태 읽기 전용 (uXRCE-DDS의 /fmu/out 토픽 구독만, 드론에 아무것도 보내지 않음)"""
import math
import time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

try:
    from px4_msgs import msg as px4
except ImportError:  # px4_msgs 작업공간을 불러오지 않은 경우: 웹 화면은 그대로 동작
    px4 = None

NAV = {0: 'Manual', 1: 'Altitude', 2: 'Position', 3: 'Mission', 4: 'Hold', 5: 'Return', 10: 'Acro', 14: 'Offboard',
       15: 'Stabilized', 17: 'Takeoff', 18: 'Land', 19: 'Follow', 20: 'Precision Land', 21: 'Orbit', 22: 'VTOL Takeoff'}
# 화면에 보여줄 경고만 (offboard/미션 없음 등은 평소에도 켜져 있어 제외)
FLAGS = {'manual_control_signal_lost': '조종기 없음', 'gcs_connection_lost': '지상국 없음', 'local_position_invalid': '위치 모름',
         'home_position_invalid': '홈 위치 없음', 'attitude_invalid': '자세 이상', 'battery_unhealthy': '배터리 이상',
         'fd_critical_failure': '치명적 고장', 'fd_motor_failure': '모터 고장', 'geofence_breached': '지오펜스 이탈'}


class DroneStatus:
    TOPICS = {'vehicle_status': 'VehicleStatus', 'battery_status': 'BatteryStatus', 'vehicle_gps_position': 'SensorGps',
              'vehicle_attitude': 'VehicleAttitude', 'vehicle_land_detected': 'VehicleLandDetected', 'failsafe_flags': 'FailsafeFlags'}

    def __init__(self, node):
        self.node, self.last, self.seen, self.subs = node, {}, {}, {}
        if px4:
            # 구독 전용 노드를 executor에 넣지 않음: 100Hz 토픽마다 파이썬이 깨어나지 않고 poll()이 최신값만 꺼냄
            self.reader = Node('drone_status_reader')
            node.create_timer(2.0, self.discover)
            node.create_timer(0.5, self.poll)

    def discover(self):
        # 펌웨어에 따라 토픽 이름 뒤에 _v1 같은 버전이 붙으므로 실제 이름을 찾아 구독
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        names = [t for t, _ in self.node.get_topic_names_and_types() if t.startswith('/fmu/out/')]
        for key, cls in self.TOPICS.items():
            if key in self.subs:
                continue
            topic = next((t for t in names if t[9:] == key or t[9:].rsplit('_v', 1)[0] == key), None)
            if topic:
                self.subs[key] = self.reader.create_subscription(getattr(px4, cls), topic, lambda m: None, qos)

    def poll(self):
        for key, sub in self.subs.items():
            got = sub.handle.take_message(sub.msg_type, False)
            if got is not None:
                self.last[key], self.seen[key] = got[0], time.monotonic()

    def fresh(self, key, limit=4.0):
        return self.last.get(key) if time.monotonic() - self.seen.get(key, -1e9) < limit else None

    def snapshot(self):
        if px4 is None:
            return {'connected': False, 'reason': 'px4_msgs 없음'}
        st = self.fresh('vehicle_status')
        if st is None:
            return {'connected': False}
        num = lambda v, d=1: round(float(v), d) if math.isfinite(v) else None
        out = {'connected': True, 'armed': st.arming_state == 2, 'mode': NAV.get(st.nav_state, f'모드 {st.nav_state}'),
               'failsafe': bool(st.failsafe), 'preflight': bool(st.pre_flight_checks_pass)}
        if (b := self.fresh('battery_status')) and b.connected:
            out['battery'] = {'v': num(b.voltage_v), 'a': num(b.current_a), 'cells': b.cell_count, 'warning': b.warning,
                              'pct': num(b.remaining * 100, 0) if b.remaining >= 0 else None}
        if g := self.fresh('vehicle_gps_position'):
            out['gps'] = {'fix': g.fix_type, 'sats': g.satellites_used}
        if a := self.fresh('vehicle_attitude'):
            w, x, y, z = map(float, a.q)
            out['att'] = [num(math.degrees(v)) for v in (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                          math.asin(max(-1., min(1., 2*(w*y-z*x)))), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))]
        if l := self.fresh('vehicle_land_detected'):
            out['landed'] = bool(l.landed)
        if f := self.fresh('failsafe_flags'):
            out['flags'] = [ko for k, ko in FLAGS.items() if getattr(f, k, False)]
        return out
