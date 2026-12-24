"""
부저 제어 (Raspberry Pi 5, 외부 라이브러리 없이 리눅스 GPIO v2 uAPI 사용)
배선: 부저(+ 또는 모듈 I/O) = GPIO27 (물리 핀 13), GND = 물리 핀 14

사용:
  python3 buzzer.py test            # 패턴 ① HIGH 짧게 3번 ② 2kHz 1초 ③ LOW 길게 2번
  python3 buzzer.py beep [횟수]      # 기본 방식(--mode)으로 삐 소리
옵션: --mode active-high | active-low | passive   --line GPIO27
"""
import argparse
import fcntl
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gpio_button import find_line, GPIO_V2_GET_LINE_IOCTL, FLAG_INPUT  # noqa: E402

FLAG_OUTPUT = 1 << 3
FLAG_BIAS_DISABLED = 1 << 10
GPIO_V2_LINE_SET_VALUES_IOCTL = (3 << 30) | (16 << 16) | (0xB4 << 8) | 0x0F
GPIO_V2_LINE_SET_CONFIG_IOCTL = (3 << 30) | (272 << 16) | (0xB4 << 8) | 0x0D


class Buzzer:
    def __init__(self, line="GPIO27", mode="active-high"):
        self.mode = mode
        chip, offset = find_line(line)
        req = bytearray(592)
        struct.pack_into("I", req, 0, offset)
        req[256:256 + 32] = b"rs4-buzzer".ljust(32, b"\0")
        struct.pack_into("QI", req, 288, FLAG_OUTPUT, 0)
        struct.pack_into("II", req, 288 + 272, 1, 0)
        fd = os.open(chip, os.O_RDONLY)
        try:
            fcntl.ioctl(fd, GPIO_V2_GET_LINE_IOCTL, req)
        finally:
            os.close(fd)
        self.fd = struct.unpack_from("i", req, 588)[0]
        self.off()

    def _set(self, v):
        fcntl.ioctl(self.fd, GPIO_V2_LINE_SET_VALUES_IOCTL, bytearray(struct.pack("QQ", v & 1, 1)))

    def on(self):
        self._set(0 if self.mode == "active-low" else 1)

    def off(self):
        self._set(1 if self.mode == "active-low" else 0)

    def tone(self, freq, sec):
        """패시브 부저용 소프트웨어 사각파 (정확도는 대략)"""
        half = 1.0 / freq / 2
        end = time.perf_counter() + sec
        t = time.perf_counter()
        v = 0
        while t < end:
            v ^= 1
            self._set(v)
            t += half
            while time.perf_counter() < t:
                pass
        self._set(0)

    def beep(self, count=1, on_s=0.12, off_s=0.12, freq=2000):
        for i in range(count):
            if self.mode == "passive":
                self.tone(freq, on_s)
            else:
                self.on(); time.sleep(on_s); self.off()
            if i < count - 1:
                time.sleep(off_s)

    # 추적 대상(차량) 발견 알림: 삐-- 삐-- 삐-- 삐 삐 (길게 0.3초 x3, 짧게 0.08초 x2, 간격 0.05초)
    ALERT = (0.3, 0.3, 0.3, 0.08, 0.08)

    def alert(self, gap=0.05):
        for on_s in self.ALERT:
            if self.mode == "passive":
                self.tone(2000, on_s)
            else:
                self.on(); time.sleep(on_s); self.off()
            time.sleep(gap)

    def release(self):
        """입력(하이 임피던스)으로 바꾼 뒤 해제: 어떤 종류의 부저든 계속 울리지 않게"""
        cfg = bytearray(272)
        struct.pack_into("QI", cfg, 0, FLAG_INPUT | FLAG_BIAS_DISABLED, 0)
        try:
            fcntl.ioctl(self.fd, GPIO_V2_LINE_SET_CONFIG_IOCTL, cfg)
        finally:
            os.close(self.fd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["test", "beep", "alert"])
    ap.add_argument("count", nargs="?", type=int, default=1)
    ap.add_argument("--mode", default="active-high", choices=["active-high", "active-low", "passive"])
    ap.add_argument("--line", default="GPIO27")
    a = ap.parse_args()
    if a.cmd in ("beep", "alert"):
        b = Buzzer(a.line, a.mode)
        try:
            b.alert() if a.cmd == "alert" else b.beep(a.count)
        finally:
            b.release()
        return
    print("① HIGH 신호: 짧게 3번", flush=True)
    b = Buzzer(a.line, "active-high"); b.beep(3, 0.15, 0.15); b.release(); time.sleep(1.5)
    print("② 2kHz 사각파: 높은 음 1초", flush=True)
    b = Buzzer(a.line, "passive"); b.tone(2000, 1.0); b.release(); time.sleep(1.5)
    print("③ LOW 신호: 길게 2번", flush=True)
    b = Buzzer(a.line, "active-low"); b.beep(2, 0.5, 0.4); b.release()
    print("끝 (핀은 입력 상태로 복귀)", flush=True)


if __name__ == "__main__":
    main()
