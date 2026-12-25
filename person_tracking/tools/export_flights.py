"""녹화에서 비행(시동 켜짐~꺼짐)마다 파일 2개를 만듦: python tools/export_flights.py recordings/<이름> <저장 폴더>
<날짜_시각>_비행.mcap : 컬러·뎁스·라이다·드론 위치·짐벌 각도 원본 (ros2 bag play로 재생)
<날짜_시각>_비행.mp4  : 카메라 | 뎁스 | 라이다를 나란히 놓은 보기용 영상. 원본 녹화는 바꾸지 않음"""
import shutil, subprocess, sys, time
from pathlib import Path
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import recording_preview as rp
rp.RANGE = 12.0
PAD, MIN, FPS, H = 5, 12, 15, 480
NAV = {2: 'POSITION', 3: 'MISSION', 4: 'HOLD', 5: 'RETURN', 21: 'ORBIT'}


def reader(d, keep=None):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(d), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    ty = {t.name: t for t in r.get_all_topics_and_types()}
    if keep: r.set_filter(rosbag2_py.StorageFilter(topics=[n for n in ty if keep(n)]))
    return r, ty


def flights(d):
    r, ty = reader(d, lambda n: 'vehicle_status' in n or 'camera_info' in n); on = None; out = []; info = []; nav = []
    while r.has_next():
        n, b, t = r.read_next()
        if 'camera_info' in n: info.append((n, b)); continue
        m = deserialize_message(b, get_message(ty[n].type)); nav.append((t, m.nav_state)); armed = m.arming_state == 2
        if armed and on is None: on = t
        if not armed and on is not None: out.append((on, t)); on = None
        last = t
    if on is not None: out.append((on, last))
    return [f for f in out if (f[1]-f[0])/1e9 >= MIN], info, nav


def export(d, a, b, info, nav, dest):
    name = time.strftime('%Y%m%d_%H%M%S', time.localtime(a/1e9))+'_flight'; tmp = dest/(name+'.tmp'); a0, b0 = a-PAD*10**9, b+PAD*10**9
    shutil.rmtree(tmp, ignore_errors=True); r, ty = reader(d); w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(tmp), storage_id='mcap', storage_preset_profile='zstd_fast'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for t in ty.values(): w.create_topic(t)
    done = set()
    for n, data in info:  # 카메라 정보는 녹화 처음에 한 번만 저장되므로 비행마다 앞에 넣음
        if n not in done: w.write(n, data, a0); done.add(n)
    views = [k for k in rp.VIEWS if k in ty]; W = sum(rp.VIEWS[k][2] for k in views)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-threads', '1', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '25',
                           '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(dest/(name+'.tmp.mp4'))], stdin=subprocess.PIPE)
    frame = {k: np.zeros((H, rp.VIEWS[k][2], 3), np.uint8) for k in views}; count = dict.fromkeys(ty, 0); seen = set(); i = 0; t0 = None; j = 0
    r.seek(a0)
    while r.has_next():
        n, data, t = r.read_next()
        if t < a0: continue
        if t > b0+10**9: break
        if t > b0: continue
        if 'camera_info' not in n: w.write(n, data, t)
        count[n] += 1
        if n not in rp.VIEWS: continue
        t0 = t if len(seen) < len(views) else t0
        while len(seen) == len(views) and t0+i/FPS*1e9 <= t:
            now = t0+i/FPS*1e9
            while j+1 < len(nav) and nav[j+1][0] <= now: j += 1
            im = np.hstack([frame[k] for k in views]); x = 0
            for k in views: cv2.putText(im, rp.VIEWS[k][0].upper(), (x+10, H-14), 0, .6, (0, 255, 255), 1, cv2.LINE_AA); x += rp.VIEWS[k][2]
            cv2.putText(im, f"{time.strftime('%H:%M:%S', time.localtime(now/1e9))}  {(now-a)/1e9:+.0f}s  {NAV.get(nav[j][1], nav[j][1])}", (10, 26), 0, .7, (0, 255, 255), 2, cv2.LINE_AA)
            ff.stdin.write(im.tobytes()); i += 1
        seen.add(n); frame[n] = rp.VIEWS[n][1](data)
    del w; ff.stdin.close(); assert ff.wait() == 0
    f = list(tmp.glob('*.mcap')); assert len(f) == 1; f[0].replace(dest/(name+'.mcap')); shutil.rmtree(tmp); (dest/(name+'.tmp.mp4')).replace(dest/(name+'.mp4'))
    c = lambda s: next((v for k, v in count.items() if s in k and 'info' not in k), 0)
    print(f"{name} 비행 {(b-a)/1e9:.0f}초 | 컬러 {c('color')} 뎁스 {c('depth')} 라이다 {c('velodyne')} 짐벌 {c('gimbal_pose')} 위치 {c('local_position')} | 영상 {i/FPS:.0f}초 | mcap {(dest/(name+'.mcap')).stat().st_size/1e6:.0f} MB, mp4 {(dest/(name+'.mp4')).stat().st_size/1e6:.0f} MB", flush=True)


if __name__ == '__main__':
    src, dest = Path(sys.argv[1]), Path(sys.argv[2]); dest.mkdir(parents=True, exist_ok=True); fl, info, nav = flights(src)
    for a, b in fl: export(src, a, b, info, nav, dest)
    print('완료', src.name, len(fl), '번')
