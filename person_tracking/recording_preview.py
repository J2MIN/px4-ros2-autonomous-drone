"""녹화를 종류별 영상으로 변환: python recording_preview.py recordings/<이름>
→ color.mp4 (RGB), depth.mp4 (흑백: 밝을수록 가까움), lidar.mp4 (위에서 본 모습). 시작 시각과 길이가 같아 나란히 재생 가능"""
import subprocess, sys
from pathlib import Path
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2
W, H, FPS, RANGE = 640, 480, 15, 8.0  # 라이다 표시 반경 8m


def color_view(data):
    a = cv2.imdecode(np.frombuffer(bytes(deserialize_message(data, CompressedImage).data), np.uint8), cv2.IMREAD_COLOR)
    return cv2.rotate(cv2.resize(a, (W, H)), cv2.ROTATE_180)  # 카메라가 거꾸로 달려 있어 영상만 돌림 (원본 데이터는 그대로)


def depth_view(data):
    a = cv2.imdecode(np.frombuffer(bytes(deserialize_message(data, CompressedImage).data)[12:], np.uint8), cv2.IMREAD_UNCHANGED)
    v = (255 - np.clip(a/6000*225, 0, 225)).astype(np.uint8); v[a == 0] = 0  # 0~6m, 검정 = 거리를 재지 못한 곳
    return cv2.rotate(cv2.cvtColor(cv2.resize(v, (W, H)), cv2.COLOR_GRAY2BGR), cv2.ROTATE_180)


def lidar_view(data):
    m = deserialize_message(data, PointCloud2)
    v = np.zeros((H, H, 3), np.uint8); c, k = H//2, H/2/RANGE
    for r in (2, 4, 6, 8): cv2.circle(v, (c, c), int(r*k), (60, 45, 35), 1)
    off = {f.name: f.offset for f in m.fields}; raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
    x, y, z = (raw[:, off[i]:off[i]+4].copy().view('<f4').ravel() for i in 'xyz'); u, w = (c-y*k).astype(int), (c-x*k).astype(int)
    ok = (u >= 0) & (u < H) & (w >= 0) & (w < H); col = cv2.applyColorMap(np.clip((z+1)/2.5*255, 0, 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO)[:, 0]
    v[w[ok], u[ok]] = col[ok]; cv2.circle(v, (c, c), 3, (255, 255, 255), -1)
    return v


VIEWS = {'/camera/camera/color/image_raw/compressed': ('color', color_view, W),
         '/camera/camera/depth/image_rect_raw/compressedDepth': ('depth', depth_view, W), '/velodyne_points': ('lidar', lidar_view, H)}


def main(d):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(d), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    out, frame, seen = {}, {}, set()
    for t in r.get_all_topics_and_types():
        if t.name not in VIEWS: continue
        name, _, w = VIEWS[t.name]; frame[name] = bytes(w*H*3)
        out[name] = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{H}', '-r', str(FPS), '-i', '-', '-threads', '1',
                                      '-c:v', 'libx264', '-preset', 'ultrafast', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(d/f'{name}.tmp.mp4')], stdin=subprocess.PIPE)
    t0 = last = None; i = 0
    def emit(until):
        nonlocal i
        while t0 + i/FPS*1e9 <= until and i < 30000:
            for k, f in out.items(): f.stdin.write(frame[k])
            i += 1
    while r.has_next():
        topic, data, t = r.read_next()
        if topic not in VIEWS: continue
        name, view, _ = VIEWS[topic]
        if t0 is None: t0 = t
        # 모든 종류가 한 번씩 들어온 뒤부터 영상 시작 (앞부분이 검게 나오지 않게)
        if len(seen) < len(out): t0 = t
        else: emit(t)
        seen.add(name); frame[name] = view(data).tobytes(); last = t
    if last is not None: emit(last)
    for f in out.values(): f.stdin.close()
    good = [k for k, f in out.items() if f.wait() == 0 and k in seen and i]
    for k in out:
        tmp = d/f'{k}.tmp.mp4'
        if k in good: tmp.replace(d/f'{k}.mp4')
        else: tmp.unlink(missing_ok=True)
    if not good: sys.exit('저장된 데이터가 없습니다')
    print(good, f'{i}장면, {i/FPS:.1f}초')


if __name__ == '__main__': main(Path(sys.argv[1]))
