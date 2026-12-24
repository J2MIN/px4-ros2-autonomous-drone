"""추적 노드용 짐벌 어댑터: CAN 대신 MAVLink 브리지(mavlink_bridge.py)를 거쳐 PX4 짐벌 매니저로 제어

gimbal.Gimbal 과 같은 인터페이스(attitude, position, duration, close)라서 node.py는 그대로 사용합니다.
각도는 '기체 기준'(yaw 0 = 기체 앞)입니다. 추적 로직은 기준점(home) 대비 상대 이동만 쓰므로 문제 없습니다.
"""
import json
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String


class BridgeGimbal:
    def __init__(self, stale_s=0.5, wait_s=2.0):
        self.duration = 2  # gimbal.Gimbal 호환용 (실제 이동 시간은 브리지가 거리로 계산)
        self.stale_s = stale_s
        self.latest = None
        self.lock = threading.Lock()
        self.acquired = False
        # 추적 노드의 콜백과 독립적으로 자세를 받도록 내부 노드를 별도 스레드에서 실행
        self.node = rclpy.create_node('person_tracker_gimbal_client')
        self.sp_pub = self.node.create_publisher(String, '/gimbal_bridge/setpoint', 10)
        self.ctl_pub = self.node.create_publisher(String, '/gimbal_bridge/control', 10)
        self.node.create_subscription(String, '/gimbal_bridge/attitude', self._attitude_cb, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and self.latest is None:
            time.sleep(0.05)
        if self.latest is None:
            self.close()
            raise RuntimeError('MAVLink 짐벌 브리지(/gimbal_bridge/attitude) 응답 없음')

    def _attitude_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.latest = (d['yaw'], d['pitch'], d.get('roll', 0.0), time.monotonic(), d.get('fault', 0))

    def attitude(self):
        with self.lock:
            latest = self.latest
        if latest is None or time.monotonic() - latest[3] > self.stale_s:
            raise RuntimeError('MAVLink 짐벌 자세 정보가 끊겼습니다')
        yaw, pitch, roll, _, fault = latest
        # 브리지가 CAN 오류를 알리면 기존 안전장치(CAN 오류 → 제어 중지)와 같은 경로로 처리
        if fault & 128:  # GIMBAL_DEVICE_ERROR_FLAGS_COMMS_ERROR
            raise RuntimeError('짐벌 CAN 통신 오류 (브리지)')
        return yaw, pitch, roll

    def set_control(self, acquire):
        """PX4 짐벌 매니저 제어권 얻기/반납"""
        if acquire == self.acquired:
            return
        msg = String()
        msg.data = json.dumps({'acquire': bool(acquire)})
        self.ctl_pub.publish(msg)
        self.acquired = bool(acquire)

    def position(self, yaw, pitch):
        self.set_control(True)  # 수동 조정 등에서 처음 움직일 때도 제어권 확보
        msg = String()
        msg.data = json.dumps({'yaw': float(yaw), 'pitch': float(pitch)})
        self.sp_pub.publish(msg)

    def close(self):
        try:
            self.set_control(False)
            time.sleep(0.1)
        finally:
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
