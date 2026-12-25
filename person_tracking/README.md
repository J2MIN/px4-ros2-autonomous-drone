# D455 + YOLOv8n + DJI RS4 사람 자동 추적

Ubuntu 24.04 / Raspberry Pi 5 / ROS 2 Jazzy.

> 사람 추적기로 시작한 모듈이며, 현재 기본 추적 대상은 차량(COCO 2, 3, 5, 7)입니다.
> 아래 설명의 "사람"은 현재 추적 대상을 뜻합니다. 사람을 추적하려면 `-p target_classes:=[0]`을 사용합니다.

## 실행

카메라 노드가 실행 중이어야 합니다. 이미 실행 중이면 중복 실행하지 않습니다.

```bash
bash ~/realsense/start-ros2-camera.sh
```

사람 검출 및 ID 추적만 실행:

```bash
~/person_tracking/start.sh
```

짐벌 자동 제어를 포함하여 실행:

```bash
~/person_tracking/start.sh --ros-args -p enable_gimbal:=true
```

CAN 어댑터를 다시 연결하거나 재부팅한 경우 먼저 실행:

```bash
bash ~/Desktop/CAN-RS4/setup-can.sh
```

노드 실행 중 짐벌 제어 끄기/켜기:

```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /person_tracker/enable_gimbal std_srvs/srv/SetBool '{data: false}'
ros2 service call /person_tracker/enable_gimbal std_srvs/srv/SetBool '{data: true}'
```

프로그램 종료는 Ctrl+C. 사람을 찾지 못하면 현재 위치를 유지하며 탐색 회전하지 않습니다.
진행 중이던 최대 0.2초의 위치 이동은 완료될 수 있습니다.

## 동작

1. D455 RGB 토픽의 최신 프레임만 사용합니다. 입력 큐를 쌓지 않습니다.
2. YOLOv8n, 입력 320x320, confidence 0.45, `target_classes`에 지정한 COCO 클래스만 검출합니다.
3. ByteTrack으로 사람 ID를 유지합니다. 최초에는 가장 큰 사람 상자를 선택합니다.
4. 동일 대상을 연속 3회 검출하면 제어합니다. 대상이 가려지면 이동을 중단하고
   2초간 같은 ID를 기다린 뒤, 여전히 없으면 다른 사람을 선택합니다.
5. 사람 상자 중심 오차를 0.05초 시정수로 필터링하고, 카메라 내부 파라미터로
   각도 오차를 구합니다. 각도 오차에 비례하는 속도를 tanh 곡선으로 제한해
   멀면 빠르고 가까우면 느리게 움직입니다. 최대 속도 60도/초, 가속도
   160도/초²이며 방향을 바꿀 때 먼저 속도를 0으로 줄입니다.
6. 20Hz에서 0.2초짜리 겹치는 유한 위치 궤적을 갱신합니다. 속도 명령을
   무기한 유지하지 않으며, 한 번의 목표 오프셋은 최대 12도입니다. roll은
   제어하지 않습니다. 시작 자세 기준 yaw ±60도, pitch ±25도, pitch 절대
   범위 -25~45도 제한을 유지합니다.
7. 각 축은 중심 오차가 반화면 크기의 3.5% 이내면 정지하고 6% 이상
   벗어나야 다시 움직입니다(640×480에서 x 약 11px 정지/19px 재시작,
   y 약 8px 정지/14px 재시작). 검출 상자의 미세한 떨림으로 좌우 왕복하지
   않도록 정지 기준과 재시작 기준을 분리했습니다.
8. 원본 영상 지연 0.6초 초과, 대상 소실, 미확인 ID에서는 추가 추적 보정을
   중단하고 진행 중인 목표가 있으면 현재 자세 유지 명령을 보냅니다.
   CAN 오류는 제어를 비활성화합니다. 대상 ID가 바뀌면 필터와 속도를
   초기화합니다.

일반적인 정방향 장착을 기준으로 yaw_sign=1.0, pitch_sign=-1.0입니다.
장착 방향에 따라 부호 변경 가능:

```bash
~/person_tracking/start.sh --ros-args -p enable_gimbal:=true -p yaw_sign:=-1.0
```

검출과 추적은 같은 사람의 신원을 식별하는 기능이 아닙니다. 가림이나 재진입 후
ID가 바뀔 수 있습니다. 원본 깊이 영상은 RGB에 정렬되지 않아 거리 제어에는
사용하지 않습니다. 본 노드는 영상 중심을 따라 회전만 제어합니다.

## ROS 인터페이스

- 입력: `/camera/camera/color/image_raw`, `/camera/camera/color/camera_info`
- `/person_tracker/tracks`: `std_msgs/msg/String` JSON, 사람 ID/상자/confidence,
  선택 ID, 영상 오차, 추론 시간, 원본 프레임 지연
- `/person_tracker/annotated/compressed`: `sensor_msgs/msg/CompressedImage`, JPEG
  추적 상자 영상. 구독자가 있을 때만 인코딩합니다.
- `/person_tracker/gimbal_status`: `std_msgs/msg/String` JSON, 현재 자세,
  명령 목표 자세, centered/moving/stale_frame/waiting_for_person/fault 상태
- `/person_tracker/enable_gimbal`: `std_srvs/srv/SetBool`

```bash
ros2 topic echo /person_tracker/tracks
ros2 topic echo /person_tracker/gimbal_status
```

모델: `models/yolov8n.pt`, NCNN 변환본: `models/yolov8n_ncnn_model/`.
Python 라이브러리는 `.venv/`에 설치되어 시스템 Python과 분리됩니다.

## 출처

- https://docs.ultralytics.com/modes/track/ (YOLO + ByteTrack)
- https://docs.ultralytics.com/integrations/ncnn/ (ARM 추론)
- https://github.com/Jungoari/CAN-RS4 (DJI CRC/CAN)
- https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/drivers/mount-djirs2-driver.lua

Ultralytics 코드/모델의 라이선스는 AGPL-3.0 또는 해당 상용 라이선스를 따릅니다.
DJI 프로토콜 코드(`rs4_person_tracker/dji_protocol.py`)는 외부 코드라 이 저장소에 포함하지 않았습니다. 위 CAN-RS4 출처를 참고하세요.

## 부드러운 제어 설정

기본값: control_hz=20.0, move_duration=0.2, gain=2.8, max_speed=60.0,
acceleration=160.0, filter_tau=0.05, deadband=0.035, resume_band=0.06.
현재는 속도를 계산한 뒤 짧은 유한 위치 명령으로 변환합니다.
`gain`은 각도 오차를 각속도로 바꾸는 비례 이득입니다.

더 느리게 하려면:

```bash
~/person_tracking/start.sh --ros-args -p enable_gimbal:=true -p max_speed:=25.0 -p acceleration:=50.0 -p gain:=1.2
```

## 실시간 웹 화면

```bash
~/person_tracking/start-web.sh
```

같은 네트워크에서 http://<raspberry-pi-ip>:8080 에 접속합니다.
사람 ID/추적 상자 영상, 처리 FPS, 추론 시간, yaw/pitch와 자동 추적 시작/중지
버튼이 표시됩니다. `/snapshot.jpg`는 현재 프레임이며, `/stream.mjpg`는 MJPEG,
`/api/state`는 상태 JSON입니다. 카메라 영상은 이 서버에 녹화하지 않습니다.
웹 서버는 8080 포트에서 실행되며 공개 인터넷 배포나 포트 포워딩은 설정하지 않습니다.

## 이동 범위 · 수동 조정 (2026-11-09 추가)

- 기본 이동 범위: **기준점 기준 yaw ±30도**(`yaw_span_deg`), **pitch 제한 없음**.
  pitch 제한이 필요하면 `-p pitch_limit:=true` (기준점 ±25도, 절대 -25~45도 안).
- 기준점은 자동 추적과 수동 조정이 함께 씁니다. 처음 수동 조정하거나 추적을 시작할 때 현재 자세로 정해지고,
  이후 추적을 껐다 켜도 유지됩니다. 웹 UI의 「현재 위치를 기준점으로」로 다시 정할 수 있습니다.
- 웹 UI 수동 조정: 자동 추적이 꺼져 있을 때만 동작. yaw/pitch ±1·±5도, 「기준점으로 복귀」,
  키보드 ←→(yaw) ↑↓(pitch), Shift = 5도. 약 30도/초로 이동하며 범위 밖으로는 움직이지 않습니다.
- ROS: `/person_tracker/manual_cmd` (`std_msgs/String` JSON: `{"cmd":"jog","yaw":1,"pitch":0}`,
  `{"cmd":"home"}`, `{"cmd":"set_home"}`), 웹 API: `POST /api/manual`.
- 카메라를 거꾸로 장착한 경우: `-p image_rotate_180:=true`.

## GPIO 버튼으로 자동 추적 시작 (2026-11-09 추가)

배선: 푸시버튼을 **GPIO17(물리 핀 11)** 과 **GND(물리 핀 9)** 사이에 연결. 내부 풀업 사용, 저항 불필요.

- 짧게 누름: 자동 추적 시작. 추적기가 꺼져 있으면 카메라·추적기(영상 180도 회전)·웹 화면을 켜고 추적까지 시작.
- 2초 이상 누름: 자동 추적 중지 (짐벌은 현재 자세 유지).
- 버튼만 시험: `python3 ~/person_tracking/gpio_button.py --test`
- 부팅 시 자동 대기 + can0 자동 활성화 설치(1회): `sudo bash ~/person_tracking/systemd/install.sh`
- 로그: `~/runlogs/button.log`. 외부 GPIO 라이브러리 없이 리눅스 GPIO 문자 장치를 직접 사용.
