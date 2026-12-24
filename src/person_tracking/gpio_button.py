"""
GPIO 푸시버튼으로 자동 추적 시작 (Raspberry Pi 5 / Ubuntu 24.04)

배선: 버튼 한쪽 = GPIO17 (물리 핀 11), 다른 쪽 = GND (물리 핀 9)
      내부 풀업 사용 -> 외부 저항 불필요. 누르면 LOW.

동작:
- 짧게 누름(< 2초): 자동 추적 시작
    꺼져 있는 것(카메라·라이다·추적기·웹 화면)을 먼저 켜고 짐벌 추적까지 시작
- 길게 누름(>= 2초): 자동 추적 중지 (짐벌은 현재 자세 유지)

외부 라이브러리 없이 리눅스 GPIO 문자 장치(v2 uAPI)를 ioctl로 직접 사용.
"""
import argparse
import fcntl
import os
import select
import struct
import subprocess
import sys
import time
from pathlib import Path

HOME = Path.home()
TRACKING = HOME / "person_tracking"
LOGDIR = HOME / "runlogs"

# ---------------- 리눅스 GPIO v2 uAPI (linux/gpio.h) ----------------
def _iowr(nr, size):
    return (3 << 30) | (size << 16) | (0xB4 << 8) | nr

GPIO_GET_CHIPINFO_IOCTL = (2 << 30) | (68 << 16) | (0xB4 << 8) | 0x01
GPIO_V2_GET_LINEINFO_IOCTL = _iowr(0x05, 256)
GPIO_V2_GET_LINE_IOCTL = _iowr(0x07, 592)
GPIO_V2_LINE_GET_VALUES_IOCTL = _iowr(0x0E, 16)

FLAG_INPUT = 1 << 2
FLAG_EDGE_RISING = 1 << 4
FLAG_EDGE_FALLING = 1 << 5
FLAG_BIAS_PULL_UP = 1 << 8
ATTR_ID_DEBOUNCE = 3
EVENT_RISING, EVENT_FALLING = 1, 2


def chip_label(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        buf = bytearray(68)
        fcntl.ioctl(fd, GPIO_GET_CHIPINFO_IOCTL, buf)
        name, label, lines = struct.unpack("32s32sI", buf)
        return label.split(b"\0")[0].decode(), lines
    finally:
        os.close(fd)


def find_line(name):
    """이름(예: GPIO17)으로 칩 경로와 오프셋 찾기. 실패 시 pinctrl-rp1 칩의 같은 번호로."""
    num = int(name.replace("GPIO", ""))
    fallback = None
    for chip in sorted(Path("/dev").glob("gpiochip*")):
        try:
            label, lines = chip_label(chip)
        except OSError:
            continue
        fd = os.open(chip, os.O_RDONLY)
        try:
            for off in range(lines):
                info = bytearray(256)
                struct.pack_into("I", info, 64, off)
                fcntl.ioctl(fd, GPIO_V2_GET_LINEINFO_IOCTL, info)
                if info[:32].split(b"\0")[0].decode() == name:
                    return str(chip), off
        finally:
            os.close(fd)
        if label == "pinctrl-rp1":
            fallback = (str(chip), num)
    if fallback:
        return fallback
    raise RuntimeError(f"{name} 라인을 찾지 못했습니다.")


def request_input(chip, offset, debounce_us=20000):
    """풀업 입력 + 양쪽 엣지 이벤트 + 커널 디바운스로 라인 요청. 이벤트 fd 반환."""
    req = bytearray(592)
    struct.pack_into("I", req, 0, offset)                       # offsets[0]
    req[256:256 + 32] = b"rs4-button".ljust(32, b"\0")          # consumer
    cfg = 288                                                   # config 시작
    flags = FLAG_INPUT | FLAG_BIAS_PULL_UP | FLAG_EDGE_FALLING | FLAG_EDGE_RISING
    struct.pack_into("QI", req, cfg, flags, 1)                  # config.flags, num_attrs=1
    struct.pack_into("IIQQ", req, cfg + 32, ATTR_ID_DEBOUNCE, 0, debounce_us, 1)  # attrs[0], mask=line0
    struct.pack_into("II", req, cfg + 272, 1, 16)               # num_lines, event_buffer_size
    fd = os.open(chip, os.O_RDONLY)
    try:
        fcntl.ioctl(fd, GPIO_V2_GET_LINE_IOCTL, req)
    finally:
        os.close(fd)
    return struct.unpack_from("i", req, 588)[0]


def read_value(line_fd):
    buf = bytearray(struct.pack("QQ", 0, 1))
    fcntl.ioctl(line_fd, GPIO_V2_LINE_GET_VALUES_IOCTL, buf)
    return struct.unpack("QQ", buf)[0] & 1


# ---------------- 추적 시스템 제어 ----------------
def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def running(pattern):
    return subprocess.run(["pgrep", "-f", pattern], capture_output=True).returncode == 0


def spawn(script, args, logname):
    LOGDIR.mkdir(exist_ok=True)
    out = open(LOGDIR / logname, "a")
    subprocess.Popen(["bash", str(script), *args], stdout=out, stderr=subprocess.STDOUT,
                     stdin=subprocess.DEVNULL, start_new_session=True)


def ros_call(enabled, timeout=20):
    """ros2 CLI로 /person_tracker/enable_gimbal 호출 (ROS 환경을 이 스크립트가 직접 불러오지 않도록)."""
    cmd = ("source /opt/ros/jazzy/setup.bash && ros2 service call /person_tracker/enable_gimbal "
           f"std_srvs/srv/SetBool '{{data: {str(enabled).lower()}}}'")
    r = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=timeout)
    ok = "success=True" in r.stdout
    msg = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip()[-200:]
    return ok, msg


def ensure_lidar():
    """Velodyne 라이다 드라이버가 꺼져 있으면 켜기 (~/velodyne/start-velodyne.sh)"""
    script = HOME / "velodyne/start-velodyne.sh"
    if script.exists() and not running("^/opt/ros/jazzy/lib/velodyne_driver/velodyne_driver_node"):
        log("라이다 드라이버 시작")
        spawn(script, [], "velodyne.log")


def start_tracking(args):
    ensure_lidar()
    if not running(r"[r]s4_person_tracker\.node"):
        if not running("[r]ealsense2_camera_node"):
            log("카메라 노드 시작")
            spawn(HOME / "realsense/start-ros2-camera.sh", [], "camera.log")
            time.sleep(8)
        log("추적기 시작 (짐벌 자동 추적 켜짐)")
        extra = ["-p", "image_rotate_180:=true"] if args.rotate180 else []
        spawn(TRACKING / "start.sh", ["--ros-args", "-p", "enable_gimbal:=true", "-p", "gimbal_pose_hz:=10.0", *extra], "tracker.log")
        if not running(r"[w]eb_server\.py"):
            spawn(TRACKING / "start-web.sh", [], "web.log")
        return
    ok, msg = ros_call(True)
    log(f"자동 추적 시작: {'성공' if ok else '실패'} ({msg})")


def stop_tracking():
    if not running(r"[r]s4_person_tracker\.node"):
        log("추적기가 실행 중이 아닙니다.")
        return
    ok, msg = ros_call(False)
    log(f"자동 추적 중지: {'성공' if ok else '실패'} ({msg})")


def main():
    ap = argparse.ArgumentParser(description="GPIO 버튼으로 자동 추적 시작/중지")
    ap.add_argument("--line", default="GPIO17", help="버튼 GPIO 이름 (기본 GPIO17 = 물리 핀 11)")
    ap.add_argument("--long-press", type=float, default=2.0, help="이 시간(초) 이상 누르면 중지")
    ap.add_argument("--no-rotate180", dest="rotate180", action="store_false", help="카메라 정방향 장착 시")
    ap.add_argument("--test", action="store_true", help="추적은 건드리지 않고 버튼 입력만 출력")
    args = ap.parse_args()

    chip, offset = find_line(args.line)
    fd = request_input(chip, offset)
    log(f"버튼 대기 중: {args.line} ({chip} line {offset}), 현재 값={read_value(fd)} (1=떼짐, 0=눌림)")

    ev_size = 48
    pressed_at = None
    busy_until = 0.0
    poller = select.poll()
    poller.register(fd, select.POLLIN)
    while True:
        poller.poll()
        data = os.read(fd, ev_size * 16)
        for i in range(0, len(data), ev_size):
            ts_ns, ev_id = struct.unpack_from("QI", data, i)
            t = ts_ns / 1e9
            if ev_id == EVENT_FALLING:
                pressed_at = t
                if args.test:
                    log("눌림")
            elif ev_id == EVENT_RISING and pressed_at is not None:
                held = t - pressed_at
                pressed_at = None
                if held < 0.05:
                    continue  # 잡음
                if args.test:
                    log(f"뗌 ({held:.2f}초) -> {'길게: 중지' if held >= args.long_press else '짧게: 시작'}")
                    continue
                if time.monotonic() < busy_until:
                    log("직전 명령 처리 중 - 무시")
                    continue
                busy_until = time.monotonic() + 1.0
                try:
                    if held >= args.long_press:
                        log(f"길게 누름 ({held:.1f}초)")
                        stop_tracking()
                    else:
                        log(f"짧게 누름 ({held:.2f}초)")
                        start_tracking(args)
                except Exception as exc:
                    log(f"오류: {exc}")


if __name__ == "__main__":
    main()
