"""컬러·뎁스·라이다 녹화: python recorder.py color depth lidar   (Ctrl+C 또는 SIGINT로 정상 종료)
recordings/<날짜_시각>/ 에 ROS 2 표준 형식(rosbag2, mcap)으로 저장. 다른 ROS 2 컴퓨터에서 ros2 bag play로 재생 가능
- 컬러: RGB 영상을 JPEG(품질 90)로 압축, 최대 15fps (/camera/camera/color/image_raw/compressed)
- 뎁스: 16비트 원본 값을 PNG로 무손실 압축, 최대 15fps (/camera/camera/depth/image_rect_raw/compressedDepth)
- 라이다: 거리값이 있는 점만 골라 원래 필드 그대로 저장, 10Hz (/velodyne_points)"""
# 드론 위치·자세·GPS와 짐벌 각도도 항상 함께 저장 (나중에 라이다 점을 하나의 차량 모양으로 합칠 때 필요)
import json, os, queue, shutil, signal, sys, threading, time
from pathlib import Path
import cv2
import numpy as np
import rclpy
import rosbag2_py
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2

ROOT = Path(__file__).resolve().parent/'recordings'
ACTIVE = ROOT/'.active.json'
MIN_FREE, MAX_SECONDS, CAMERA_FPS = 3e9, 30*60, 15  # 남은 공간 3GB 또는 30분이면 자동 종료
COLOR, COLOR_INFO = '/camera/camera/color/image_raw/compressed', '/camera/camera/color/camera_info'
DEPTH, INFO, LIDAR = '/camera/camera/depth/image_rect_raw/compressedDepth', '/camera/camera/depth/camera_info', '/velodyne_points'

POSE = ('/fmu/out/vehicle_attitude', '/fmu/out/vehicle_local_position', '/fmu/out/vehicle_gps_position', '/fmu/out/vehicle_status', '/person_tracker/gimbal_pose')
BIG = ('color', 'depth', 'lidar')


def free():
    return shutil.disk_usage(ROOT).free


class Recorder:
    def __init__(self, kinds):
        ROOT.mkdir(exist_ok=True)
        self.name = time.strftime('%Y%m%d_%H%M%S'); self.dir = ROOT/self.name; self.kinds = kinds
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(self.dir), storage_id='mcap', storage_preset_profile='zstd_fast'),
                         rosbag2_py.ConverterOptions('cdr', 'cdr'))
        topics = ([(COLOR, 'CompressedImage'), (COLOR_INFO, 'CameraInfo')] if 'color' in kinds else []) + ([(DEPTH, 'CompressedImage'), (INFO, 'CameraInfo')] if 'depth' in kinds else []) + ([(LIDAR, 'PointCloud2')] if 'lidar' in kinds else [])
        for i, (t, c) in enumerate(topics):
            self.writer.create_topic(rosbag2_py.TopicMetadata(i, t, 'sensor_msgs/msg/'+c, 'cdr'))
        self.count = {k: 0 for k in kinds}; self.dropped = 0; self.last = {}; self.info_sent = set()
        self.q = queue.Queue(); self.waiting = 0; self.pose = {}; self.next_id = len(topics); self.lock = threading.Lock(); self.t0 = time.time(); self.why = '사용자 정지'; self.done = threading.Event()
        # 받기(콜백)와 압축·쓰기를 분리: SD카드가 잠깐 느려져도 30개까지 버팀
        self.thread = threading.Thread(target=self.work); self.thread.start()

    def put(self, kind, m):
        if kind in ('color', 'depth'):
            t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
            if t - self.last.get(kind, -1.0) < 1/CAMERA_FPS - .008: return
            self.last[kind] = t
        if kind in BIG:
            with self.lock:
                if self.waiting >= 30: self.dropped += 1; return
                self.waiting += 1
        self.q.put((kind, m))

    def put_pose(self, topic, type_name, data):
        self.q.put(('pose', (topic, type_name, data, time.time_ns())))

    def work(self):
        while True:
            item = self.q.get()
            if item is None: return
            try: self.write(*item)
            except Exception as exc:
                self.why = f'쓰기 오류: {exc}'; self.done.set(); return
            if item[0] in BIG:
                with self.lock: self.waiting -= 1

    def write(self, kind, m):
        if kind == 'pose':  # 드론·짐벌 값은 받은 그대로 저장 (정확한 측정 시각은 메시지 안의 timestamp_sample)
            topic, type_name, data, t = m
            if topic not in self.pose:
                self.writer.create_topic(rosbag2_py.TopicMetadata(self.next_id, topic, type_name, 'cdr')); self.next_id += 1; self.pose[topic] = 0
            self.writer.write(topic, data, t); self.pose[topic] += 1; return
        t = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
        if kind in (INFO, COLOR_INFO): return self.writer.write(kind, serialize_message(m), t)
        if kind == 'color':
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width*3].reshape(m.height, m.width, 3)
            if m.encoding == 'rgb8': a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
            out = CompressedImage(header=m.header, format=m.encoding+'; jpeg compressed bgr8')
            out.data = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
            self.writer.write(COLOR, serialize_message(out), t); self.count[kind] += 1; return
        if kind == 'depth':
            a = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step//2)[:, :m.width]
            out = CompressedImage(header=m.header, format='16UC1; compressedDepth png')
            out.data = bytes(12) + cv2.imencode('.png', a, [cv2.IMWRITE_PNG_COMPRESSION, 1])[1].tobytes()  # 앞 12바이트: 표준 헤더
            self.writer.write(DEPTH, serialize_message(out), t)
        else:
            raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step); off = {f.name: f.offset for f in m.fields}
            xyz = np.stack([raw[:, off[k]:off[k]+4].copy().view('<f4').ravel() for k in 'xyz'], 1)
            keep = raw[np.isfinite(xyz).all(1) & (xyz != 0).any(1)]
            m.height, m.width, m.row_step, m.is_dense, m.data = 1, len(keep), keep.size, True, keep.tobytes()
            self.writer.write(LIDAR, serialize_message(m), t)
        self.count[kind] += 1

    def status(self):
        size = sum(f.stat().st_size for f in self.dir.glob('*.mcap')) if self.dir.exists() else 0
        return {'pid': os.getpid(), 'name': self.name, 'kinds': self.kinds, 'seconds': round(time.time()-self.t0, 1), 'count': self.count,
                'dropped': self.dropped, 'pose': sum(v for k, v in list(self.pose.items()) if 'attitude' in k or 'local_position' in k), 'bytes': size, 'free': free(), 'time': time.time()}

    def close(self):
        self.q.put(None); self.thread.join(timeout=20)
        s = self.status(); self.writer.close(); s['bytes'] = sum(f.stat().st_size for f in self.dir.glob('*.mcap'))
        s['why'] = self.why; s.pop('pid')
        (self.dir/'info.json').write_text(json.dumps(s, ensure_ascii=False)); ACTIVE.unlink(missing_ok=True)
        print(json.dumps(s, ensure_ascii=False), flush=True)


def main():
    kinds = [k for k in ('color', 'depth', 'lidar') if k in sys.argv[1:]]
    if not kinds: sys.exit(__doc__)
    ROOT.mkdir(exist_ok=True)
    if free() < MIN_FREE: sys.exit('저장 공간이 3GB보다 적습니다')
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO); n = rclpy.create_node('sensor_recorder'); r = Recorder(kinds)
    for s in (signal.SIGINT, signal.SIGTERM): signal.signal(s, lambda *_: r.done.set())
    def info(topic, m):
        if topic not in r.info_sent: r.info_sent.add(topic); r.put(topic, m)  # 렌즈 값은 바뀌지 않으므로 한 번만
    for kind, topic, lens in (('color', '/camera/camera/color/image_raw', COLOR_INFO), ('depth', '/camera/camera/depth/image_rect_raw', INFO)):
        if kind not in kinds: continue
        n.create_subscription(Image, topic, lambda m, k=kind: r.put(k, m), qos_profile_sensor_data)
        n.create_subscription(CameraInfo, lens, lambda m, t=lens: info(t, m), qos_profile_sensor_data)
    if 'lidar' in kinds: n.create_subscription(PointCloud2, LIDAR, lambda m: r.put('lidar', m), qos_profile_sensor_data)
    have = set()
    def find_pose():
        """드론 토픽은 펌웨어마다 _v1 같은 꼬리가 붙어서 이름을 찾아 구독"""
        for name, types in n.get_topic_names_and_types():
            key = next((p for p in POSE if name == p or name.rsplit('_v', 1)[0] == p), None)
            if not key or name in have: continue
            have.add(name)
            try: n.create_subscription(get_message(types[0]), name, lambda d, a=name, b=types[0]: r.put_pose(a, b, d), qos_profile_sensor_data, raw=True)
            except (ImportError, AttributeError, ValueError, ModuleNotFoundError): print('메시지 정의가 없어 저장 못 함:', name, flush=True)
    nxt = 0
    try:
        while not r.done.is_set():
            rclpy.spin_once(n, timeout_sec=.2)
            if time.time() >= nxt:
                nxt = time.time()+1; find_pose(); s = r.status(); tmp = ACTIVE.with_suffix('.tmp'); tmp.write_text(json.dumps(s)); tmp.replace(ACTIVE)
                if s['free'] < MIN_FREE: r.why = '저장 공간 부족'; break
                if s['seconds'] > MAX_SECONDS: r.why = '최대 30분 도달'; break
    except ExternalShutdownException: pass
    finally:
        r.close(); n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__': main()
