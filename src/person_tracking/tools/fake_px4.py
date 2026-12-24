"""배선 없이 MAVLink 짐벌 브리지를 시험하는 'PX4 흉내' 프로그램 (UDP)

PX4 짐벌 매니저가 하는 일 중 브리지 시험에 필요한 부분만 흉내 냅니다.
  - 자동조종기(sysid 1, compid 1) 하트비트와 기체 자세(ATTITUDE) 송신
  - 짐벌 장치(compid 154) 발견 → GIMBAL_DEVICE_INFORMATION 요청
  - --sequence: 짐벌 장치에 각도 명령(GIMBAL_DEVICE_SET_ATTITUDE)을 차례로 보내고 상태 출력
  - 매니저 흉내: 추적기(compid 191)의 GIMBAL_MANAGER_SET_PITCHYAW를 장치 명령으로 바꿔 전달,
    MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE에 수락 응답

사용 (브리지는 -p mavlink_url:=udpin:127.0.0.1:14560 로 실행):
  python3 tools/fake_px4.py --sequence           # ±10도 장치 명령 시험
  python3 tools/fake_px4.py --duration 60        # 매니저 흉내만 (추적기 경로 시험)
"""
import argparse
import math
import os
import sys
import time

os.environ.setdefault('MAVLINK20', '1')  # 짐벌 v2 메시지는 MAVLink 2 전용
from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v20 import common as m  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from rs4_person_tracker.mavlink_bridge import euler_deg_to_quat, quat_to_euler_deg  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description='PX4 짐벌 매니저 흉내 (브리지 시험용)')
    ap.add_argument('--url', default='udpout:127.0.0.1:14560')
    ap.add_argument('--sequence', action='store_true', help='±10도 장치 명령 시험 실행')
    ap.add_argument('--step', type=float, default=10.0, help='시험 각도(도)')
    ap.add_argument('--hold', type=float, default=3.0, help='각 단계 유지 시간(초)')
    ap.add_argument('--vehicle-yaw', type=float, default=0.0, help='흉내 낼 기체 heading(도)')
    ap.add_argument('--duration', type=float, default=30.0, help='--sequence 없이 실행할 시간(초)')
    a = ap.parse_args()

    conn = mavutil.mavlink_connection(a.url, source_system=1, source_component=1, dialect='common')
    mav = conn.mav
    start = time.monotonic()
    ms = lambda: int((time.monotonic() - start) * 1000)
    state = {'status': None, 'info': None, 'device': False, 'target': None, 'last_hb': 0.0, 'last_att': 0.0,
             'last_sp': 0.0}

    def pump(seconds):
        """seconds 동안 송수신 처리 (하트비트·자세 송신, 매니저 흉내, 장치 명령 20Hz 반복)"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = time.monotonic()
            if now - state['last_hb'] > 1.0:
                mav.heartbeat_send(m.MAV_TYPE_HEXAROTOR, m.MAV_AUTOPILOT_PX4, 0, 0, m.MAV_STATE_STANDBY)
                state['last_hb'] = now
            if now - state['last_att'] > 0.1:
                mav.attitude_send(ms(), 0, 0, math.radians(a.vehicle_yaw), 0, 0, 0)
                state['last_att'] = now
            if state['target'] is not None and now - state['last_sp'] > 0.05:
                yaw, pitch = state['target']
                mav.gimbal_device_set_attitude_send(1, m.MAV_COMP_ID_GIMBAL,
                                                    m.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME,
                                                    euler_deg_to_quat(0, pitch, yaw), math.nan, math.nan, math.nan)
                state['last_sp'] = now
            msg = conn.recv_match(blocking=True, timeout=0.02)
            if msg is None:
                continue
            t, comp = msg.get_type(), msg.get_srcComponent()
            if t == 'HEARTBEAT' and comp == m.MAV_COMP_ID_GIMBAL and not state['device']:
                state['device'] = True
                print('짐벌 장치 발견 (compid 154) → 정보 요청', flush=True)
                mav.command_long_send(1, m.MAV_COMP_ID_GIMBAL, m.MAV_CMD_REQUEST_MESSAGE, 0,
                                      m.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION, 0, 0, 0, 0, 0, 0)
            elif t == 'GIMBAL_DEVICE_INFORMATION':
                state['info'] = msg
                print(f'장치 정보: {msg.vendor_name} {msg.model_name}, pitch {math.degrees(msg.pitch_min):.0f}~'
                      f'{math.degrees(msg.pitch_max):.0f}도, yaw {math.degrees(msg.yaw_min):.0f}~'
                      f'{math.degrees(msg.yaw_max):.0f}도, cap=0x{msg.cap_flags:x}', flush=True)
            elif t == 'GIMBAL_DEVICE_ATTITUDE_STATUS':
                state['status'] = msg
            elif t == 'GIMBAL_MANAGER_SET_PITCHYAW' and comp == m.MAV_COMP_ID_ONBOARD_COMPUTER:
                state['target'] = (math.degrees(msg.yaw), math.degrees(msg.pitch))  # 매니저 흉내: 장치로 전달
            elif t == 'COMMAND_LONG' and msg.command == m.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE:
                who = '추적기에 제어권 부여' if msg.param1 > 0 else '제어권 반납'
                print(f'매니저 설정 요청: {who} (sysid {msg.param1:.0f}, compid {msg.param2:.0f}) → 수락', flush=True)
                mav.command_ack_send(msg.command, m.MAV_RESULT_ACCEPTED, 0, 0, msg.get_srcSystem(), comp)

    def status_text():
        s = state['status']
        if s is None:
            return '상태 수신 없음'
        _, pitch, yaw = quat_to_euler_deg(list(s.q))
        return f'보고 yaw={yaw:+6.1f} pitch={pitch:+6.1f} failure=0x{s.failure_flags:x}'

    pump(3)
    if not state['device']:
        print('짐벌 장치 하트비트 없음: 브리지가 실행 중인지 확인하세요', flush=True)
        return 1
    print(f'시작 자세: {status_text()}', flush=True)
    if a.sequence:
        s = a.step
        for yaw, pitch in [(s, 0), (0, 0), (-s, 0), (0, 0), (0, s), (0, 0), (0, -s), (0, 0)]:
            state['target'] = (yaw, pitch)
            pump(a.hold)
            print(f'명령 yaw={yaw:+5.1f} pitch={pitch:+5.1f} → {status_text()}', flush=True)
        state['target'] = None
    else:
        end = time.monotonic() + a.duration
        while time.monotonic() < end:
            pump(1)
            tgt = state['target']
            print(f'매니저 목표 {"없음" if tgt is None else f"yaw={tgt[0]:+.1f} pitch={tgt[1]:+.1f}"} → {status_text()}',
                  flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
