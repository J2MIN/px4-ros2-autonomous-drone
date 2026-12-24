"""PX4(픽스호크) ↔ DJI RS4 MAVLink 짐벌 브리지 (MAVLink Gimbal Protocol v2)

이 프로세스 하나가 MAVLink 링크와 CAN 버스를 함께 맡습니다(CAN에 명령을 보내는 프로그램은 하나뿐이어야 함).

역할 1. 짐벌 장치 (sysid=1, compid=154 MAV_COMP_ID_GIMBAL)
  - PX4 짐벌 매니저가 보내는 GIMBAL_DEVICE_SET_ATTITUDE를 받아 CAN으로 RS4를 움직입니다.
  - GIMBAL_DEVICE_ATTITUDE_STATUS(현재 자세)를 주기적으로 PX4에 보고합니다.
역할 2. 추적기 대리 (sysid=1, compid=191 MAV_COMP_ID_ONBOARD_COMPUTER)
  - ROS 2 토픽 /gimbal_bridge/setpoint 를 GIMBAL_MANAGER_SET_PITCHYAW로 바꿔 PX4 매니저에 보냅니다.
  - /gimbal_bridge/control 로 짐벌 제어권을 얻거나 반납합니다(MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE).

각도 기준(이 파일 전체): '기체 기준' yaw/pitch, 단위 도. yaw 0 = 기체 앞, pitch + = 위.
RS4 자체 각도 = 기체 기준 각도 * 부호 + yaw_zero (yaw_zero: 기체 정면을 볼 때의 RS4 yaw)

실행 예:
  .venv/bin/python -m rs4_person_tracker.mavlink_bridge --ros-args -p mavlink_url:=/dev/ttyAMA0 -p mavlink_baud:=921600
  (배선 없이 시험: -p mavlink_url:=udpin:127.0.0.1:14560 와 tools/fake_px4.py)
"""
import json
import math
import threading
import time

# ---------------- 각도 계산 (ROS·하드웨어 없이 테스트 가능) ----------------


def wrap180(deg):
    """각도를 -180~180 범위로"""
    return (deg + 180.0) % 360.0 - 180.0


def quat_to_euler_deg(q):
    """쿼터니언 [w, x, y, z] → (roll, pitch, yaw) 도 단위, ZYX 순서(MAVLink/PX4 FRD 관례)"""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def euler_deg_to_quat(roll, pitch, yaw):
    """(roll, pitch, yaw) 도 → 쿼터니언 [w, x, y, z]"""
    r, p, y = (math.radians(a) / 2 for a in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def device_setpoint(q, flags, vehicle_yaw_deg, flag_earth, flag_retract, flag_neutral):
    """GIMBAL_DEVICE_SET_ATTITUDE 내용을 기체 기준 (yaw, pitch) 도로 변환.
    반환: (yaw, pitch) / 'neutral' / None(무시: NaN 등 각도 명령이 아님)"""
    if flags & (flag_retract | flag_neutral):
        return 'neutral'
    if q is None or any(not math.isfinite(v) for v in q):
        return None  # 각속도만 담긴 명령 등 → 각도 변경 없음
    _, pitch, yaw = quat_to_euler_deg(q)
    if flags & flag_earth:
        if vehicle_yaw_deg is None:
            return None  # 기체 방향을 모르면 지구 기준 명령을 쓸 수 없음
        yaw -= vehicle_yaw_deg
    return wrap180(yaw), pitch


def move_duration(dist_deg, max_speed, min_s, max_s):
    """이동 거리에 맞춘 RS4 이동 시간(초): 짧은 스텝은 min_s, 큰 이동은 max_speed(도/초) 이하"""
    return max(min_s, min(max_s, abs(dist_deg) / max(max_speed, 1e-3)))


class RateLimiter:
    """최신 값만 보관하고 period 간격으로 하나씩 꺼내는 버퍼 (20Hz 제한용)"""

    def __init__(self, period):
        self.period = period
        self.value = None
        self.last = -1e9
        self.lock = threading.Lock()

    def put(self, value):
        with self.lock:
            self.value = value

    def take(self, now):
        with self.lock:
            if self.value is None or now - self.last < self.period:
                return None
            v, self.value, self.last = self.value, None, now
            return v


# ---------------- 브리지 노드 ----------------


def main():
    import os
    os.environ.setdefault('MAVLINK20', '1')  # 짐벌 v2 메시지(ID 280번대)는 MAVLink 2에서만 사용 가능
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from pymavlink import mavutil
    from pymavlink.dialects.v20 import common as mav
    from .gimbal import Gimbal

    class MavlinkGimbalBridge(Node):
        def __init__(self):
            super().__init__('gimbal_bridge')
            defaults = {'mavlink_url': '/dev/ttyAMA0', 'mavlink_baud': 921600, 'sysid': 1, 'autopilot_compid': 1,
                        'can_interface': 'can0', 'status_hz': 20.0, 'command_hz': 20.0,
                        'yaw_zero_deg': float('nan'),  # NaN이면 시작할 때 RS4 yaw를 기체 정면(0도)으로 사용
                        'yaw_sign': 1.0, 'pitch_sign': 1.0,
                        'pitch_min': -90.0, 'pitch_max': 30.0, 'yaw_min': -180.0, 'yaw_max': 180.0,
                        'max_speed': 45.0, 'min_move_s': 0.2, 'max_move_s': 2.0}
            for k, v in defaults.items():
                self.declare_parameter(k, v)
            p = lambda k: self.get_parameter(k).value
            self.p = p
            self.sysid = int(p('sysid'))
            self.gimbal = Gimbal(p('can_interface'), p('min_move_s'))
            yaw, pitch, _ = self.gimbal.attitude()
            self.yaw_zero = yaw if math.isnan(p('yaw_zero_deg')) else p('yaw_zero_deg')
            self.get_logger().info(f'RS4 연결: yaw={yaw:.1f} pitch={pitch:.1f}, 기체 정면 yaw_zero={self.yaw_zero:.1f}')
            self.att = (*self.from_rs4(yaw, pitch), 0.0)  # 기체 기준 (yaw, pitch, roll)
            self.att_time = 0.0
            self.fault = 0
            self.vehicle_yaw = None
            self.manager_seen = 0.0
            self.cmd = RateLimiter(1.0 / p('command_hz'))
            self.lock = threading.Lock()

            # MAVLink 연결 하나를 두 신원(compid 154, 191)이 함께 사용
            self.conn = mavutil.mavlink_connection(p('mavlink_url'), baud=int(p('mavlink_baud')), source_system=self.sysid,
                                                   source_component=mav.MAV_COMP_ID_GIMBAL, dialect='common')
            self.dev = self.conn.mav  # compid 154: 짐벌 장치
            self.cli = mav.MAVLink(self.conn, srcSystem=self.sysid, srcComponent=mav.MAV_COMP_ID_ONBOARD_COMPUTER)
            self.mav = mav
            self.boot = time.monotonic()

            self.att_pub = self.create_publisher(String, '/gimbal_bridge/attitude', 10)
            self.create_subscription(String, '/gimbal_bridge/setpoint', self.setpoint_cb, 10)
            self.create_subscription(String, '/gimbal_bridge/control', self.control_cb, 10)
            self.create_timer(1.0, self.heartbeat)
            self.stop = threading.Event()
            threading.Thread(target=self.rx_loop, daemon=True).start()
            threading.Thread(target=self.can_loop, daemon=True).start()
            self.get_logger().info(f'MAVLink 짐벌 브리지 시작: {p("mavlink_url")} ({p("mavlink_baud")} baud)')

        # ----- 공통 -----
        def ms(self):
            return int((time.monotonic() - self.boot) * 1000) & 0xFFFFFFFF

        def send(self, link, msg):
            with self.lock:  # 두 신원이 같은 포트에 쓰므로 직렬화
                link.send(msg)

        def to_rs4(self, yaw, pitch):
            return self.p('yaw_sign') * yaw + self.yaw_zero, self.p('pitch_sign') * pitch

        def from_rs4(self, yaw, pitch):
            return wrap180((yaw - self.yaw_zero) * self.p('yaw_sign')), pitch * self.p('pitch_sign')

        def heartbeat(self):
            m = self.mav
            self.send(self.dev, self.dev.heartbeat_encode(m.MAV_TYPE_GIMBAL, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE))
            self.send(self.cli, self.cli.heartbeat_encode(m.MAV_TYPE_ONBOARD_CONTROLLER, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE))

        def information(self):
            m, p = self.mav, self.p
            cap = (m.GIMBAL_DEVICE_CAP_FLAGS_HAS_PITCH_AXIS | m.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_AXIS |
                   m.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_FOLLOW | m.GIMBAL_DEVICE_CAP_FLAGS_HAS_NEUTRAL |
                   m.GIMBAL_DEVICE_CAP_FLAGS_SUPPORTS_YAW_IN_EARTH_FRAME)
            r = math.radians
            self.send(self.dev, self.dev.gimbal_device_information_encode(
                self.ms(), b'DJI', b'RS4', b'onAI-Gimbal', 0, 0, 0, cap, 0,
                0.0, 0.0, r(p('pitch_min')), r(p('pitch_max')), r(p('yaw_min')), r(p('yaw_max'))))

        # ----- 역할 1: 짐벌 장치 -----
        def rx_loop(self):
            m = self.mav
            while not self.stop.is_set():
                try:
                    msg = self.conn.recv_match(blocking=True, timeout=0.5)
                except Exception as exc:
                    self.get_logger().error(f'MAVLink 수신 오류: {exc}')
                    time.sleep(1)
                    continue
                if msg is None:
                    continue
                t = msg.get_type()
                src = (msg.get_srcSystem(), msg.get_srcComponent())
                if t == 'ATTITUDE' and src[1] == self.p('autopilot_compid'):
                    self.vehicle_yaw = math.degrees(msg.yaw)
                elif t == 'GIMBAL_DEVICE_SET_ATTITUDE' and msg.target_component in (0, m.MAV_COMP_ID_GIMBAL):
                    self.manager_seen = time.monotonic()
                    sp = device_setpoint(list(msg.q), msg.flags, self.vehicle_yaw,
                                         m.GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME,
                                         m.GIMBAL_DEVICE_FLAGS_RETRACT, m.GIMBAL_DEVICE_FLAGS_NEUTRAL)
                    if sp == 'neutral':
                        sp = (0.0, 0.0)
                    if sp is not None:
                        yaw = max(self.p('yaw_min'), min(self.p('yaw_max'), sp[0]))
                        pitch = max(self.p('pitch_min'), min(self.p('pitch_max'), sp[1]))
                        self.cmd.put((yaw, pitch))
                elif t == 'COMMAND_LONG' and msg.target_component == m.MAV_COMP_ID_GIMBAL:
                    if msg.command == m.MAV_CMD_REQUEST_MESSAGE and int(msg.param1) == m.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION:
                        self.information()
                        self.send(self.dev, self.dev.command_ack_encode(msg.command, m.MAV_RESULT_ACCEPTED, 0, 0, *src))
                    else:
                        self.send(self.dev, self.dev.command_ack_encode(msg.command, m.MAV_RESULT_UNSUPPORTED, 0, 0, *src))
                elif t == 'COMMAND_ACK' and msg.command == m.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE:
                    self.get_logger().info(f'제어권 설정 응답: result={msg.result}')

        def can_loop(self):
            m = self.mav
            period = 1.0 / self.p('status_hz')
            while not self.stop.is_set():
                started = time.monotonic()
                try:
                    sp = self.cmd.take(started)
                    if sp is not None:
                        ry, rp = self.to_rs4(*sp)
                        dist = max(abs(wrap180(sp[0] - self.att[0])), abs(sp[1] - self.att[1]))
                        self.gimbal.duration = max(1, min(20, round(10 * move_duration(
                            dist, self.p('max_speed'), self.p('min_move_s'), self.p('max_move_s')))))
                        self.gimbal.position(ry, rp)
                    yaw, pitch, roll = self.gimbal.attitude()
                    vy, vp = self.from_rs4(yaw, pitch)
                    self.att, self.att_time, self.fault = (vy, vp, roll), time.time(), 0
                except Exception as exc:
                    self.fault = m.GIMBAL_DEVICE_ERROR_FLAGS_COMMS_ERROR
                    self.get_logger().warning(f'CAN 오류: {exc}', throttle_duration_sec=2.0)
                flags = m.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME
                failure = self.fault | (0 if time.monotonic() - self.manager_seen < 3 else m.GIMBAL_DEVICE_ERROR_FLAGS_NO_MANAGER)
                vy, vp, vr = self.att
                nan = float('nan')
                self.send(self.dev, self.dev.gimbal_device_attitude_status_encode(
                    0, 0, self.ms(), flags, euler_deg_to_quat(vr, vp, vy), nan, nan, nan, failure,
                    math.radians(vy), nan, 0))
                out = String()
                out.data = json.dumps({'yaw': vy, 'pitch': vp, 'roll': vr, 'time': self.att_time,
                                       'fault': failure, 'manager': failure & m.GIMBAL_DEVICE_ERROR_FLAGS_NO_MANAGER == 0})
                self.att_pub.publish(out)
                time.sleep(max(0.0, period - (time.monotonic() - started)))

        # ----- 역할 2: 추적기 대리 (매니저 클라이언트) -----
        def setpoint_cb(self, msg):
            try:
                d = json.loads(msg.data)
                yaw, pitch = float(d['yaw']), float(d['pitch'])
            except (ValueError, KeyError, TypeError) as exc:
                self.get_logger().warning(f'잘못된 setpoint: {exc}')
                return
            m = self.mav
            nan = float('nan')
            self.send(self.cli, self.cli.gimbal_manager_set_pitchyaw_encode(
                self.sysid, self.p('autopilot_compid'), m.GIMBAL_MANAGER_FLAGS_YAW_IN_VEHICLE_FRAME, 0,
                math.radians(pitch), math.radians(wrap180(yaw)), nan, nan))

        def control_cb(self, msg):
            try:
                acquire = bool(json.loads(msg.data)['acquire'])
            except (ValueError, KeyError, TypeError):
                return
            m = self.mav
            # 제어권 얻기: 자신(sysid, 191)을 primary로 / 반납: -3(내가 가진 경우 해제)
            p1, p2 = (self.sysid, m.MAV_COMP_ID_ONBOARD_COMPUTER) if acquire else (-3, -3)
            self.send(self.cli, self.cli.command_long_encode(
                self.sysid, self.p('autopilot_compid'), m.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, 0,
                p1, p2, -1, -1, 0, 0, 0))
            self.get_logger().info('짐벌 제어권 ' + ('요청' if acquire else '반납'))

        def close(self):
            self.stop.set()
            time.sleep(0.3)
            self.gimbal.close()

    rclpy.init()
    node = MavlinkGimbalBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
