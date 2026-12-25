# Vertex | PX4 + ROS 2 Autonomous Drone

A 12S research hexacopter, built from individual parts, that detects a vehicle in flight, computes its ground coordinates, and orbits it after an operator approves, while recording LiDAR and RGB-D data.

임무 비행 중 차량을 찾아 지면 좌표를 계산하고, 사람이 승인하면 그 차량을 중심으로 원형비행하며 LiDAR·RGB-D 데이터를 기록하는 연구용 헥사콥터입니다. UBICOMP Lab 연구 프로젝트입니다.

**담당: 기체 제작부터 소프트웨어까지 전 과정 총괄.** 부품 단위 조립, 센서와 companion computer 통합, 자율비행 소프트웨어 개발, 실기체 비행 검증을 맡았습니다. 가져다 쓴 코드는 [외부 코드와 출처](#외부-코드와-출처)에 밝혔습니다.

<p align="center">
  <img src="images/hero/vertex_overview.jpg" width="640" alt="Vertex hexacopter with gimbal-mounted LiDAR and RealSense camera">
</p>

## 실기체 비행 결과

2026-12-24, 승인부터 차량 중심 원형비행까지 실기체에서 처음 완료했습니다. 승인 후 약 69초 동안 원형비행을 유지했습니다. 51초 무렵 차량이 화면 가장자리로 크게 벗어난 한계도 확인했습니다. 궤적·고도·좌표 오차는 아직 정량화하지 않았습니다. ([비행 기록](docs/06_field_validation.md))

## 동작 흐름

```mermaid
flowchart LR
    A[PX4 Mission 비행] --> B[YOLOv8n + ByteTrack<br/>차량 탐지]
    B --> C[지면 좌표 계산]
    C --> D[Hold로 정지<br/>승인 대기]
    D -->|웹 또는 조종기 승인| E[PX4 Orbit]
    D -->|무시| A
    E -->|설정한 바퀴 수 완료| A
```

드론에 비행 명령을 보내는 노드는 `target_mission` 하나입니다. 기본 실행은 좌표만 계산하며, `enable_commands:=true`로 실행하거나 대시보드에서 원형 비행을 켜야 명령을 보냅니다.

## 시스템 구성

```mermaid
flowchart TB
    CAM[RealSense D455] --> TRK[node.py<br/>탐지·추적]
    TRK <-->|CAN| GIM[DJI RS4 gimbal]
    TRK -->|tracks, gimbal pose| MIS[target_mission.py<br/>좌표 계산·임무 상태 기계]
    MIS <-->|uXRCE-DDS| PX4[Pixhawk / PX4]
    WEB[web_server.py<br/>대시보드] <-->|상태·승인| MIS
    LID[Velodyne VLP-16] --> WEB
    LID --> REC[recorder.py<br/>MCAP 녹화]
    CAM --> REC
    PX4 --> REC
```

| 구분 | 구성 |
|---|---|
| Flight controller | Pixhawk 6X, PX4 |
| Companion computer | Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy |
| Sensors | Intel RealSense D455, Velodyne VLP-16 (Puck LITE) |
| Gimbal | DJI RS4 (CAN) |
| Vision | YOLOv8n (NCNN, 320×320), ByteTrack |

<p align="center">
  <img src="images/hardware/06_companion_computer_setup.jpg" width="320" alt="Raspberry Pi 5 connected to the flight controller">
  <img src="images/hardware/07_sensor_payload.jpg" width="320" alt="LiDAR and depth camera on the gimbal">
</p>

## 핵심 구현

### 픽셀에서 차량 좌표까지 — [`geolocate.py`](person_tracking/rs4_person_tracker/geolocate.py)

- 렌즈 왜곡을 보정한 픽셀 방향을 짐벌·기체 자세로 회전해 지면과 만나는 점을 구합니다.
- 드론 위치와 짐벌 각도를 **영상 촬영 시각으로 보간**해 센서 간 시차를 줄입니다.
- 표본 20개 이상, 퍼짐 2 m 이하일 때만 후보로 확정합니다. 하향각 25° 미만은 계산하지 않습니다.
- 움직이는 차량은 등속 Kalman filter로 위치와 속도를 추정합니다.

### 임무 상태 기계와 안전 조건 — [`target_mission.py`](person_tracking/rs4_person_tracker/target_mission.py)

- 승인 전에 GPS, 위치·방향 추정, 조종기 연결, 배터리(40% 이상), 높이(4~20 m), 차량까지의 거리(60 m 이내) 등을 검사합니다.
- 조종사가 비행 모드를 바꾸면 임무를 중단하고 더는 명령을 보내지 않습니다.
- 페일세이프, 명령 거부, 진입 시간 초과, 임무 복귀 실패를 각각 처리합니다.
- 판단 로직을 ROS와 분리해 드론 없이 테스트할 수 있습니다.

### 웹 대시보드 — [`web_server.py`](person_tracking/web_server.py), [`index.html`](person_tracking/web/index.html)

실시간 영상, LiDAR 점군, 기체 상태, 승인·정지·임무 복귀, 센서 녹화를 한 화면에서 다룹니다. 점군은 화면이 요청할 때만 구독해 부하를 줄입니다.

### LiDAR 메시지 유실 해결 — [`fastdds-lidar.xml`](velodyne/fastdds-lidar.xml)

한 바퀴 점군(약 642 KB)이 Fast DDS 기본 공유 메모리(512 KB)보다 커서 버려지던 문제를 segment를 8 MB로 늘려 해결했습니다.

## 테스트

임무 규칙, 좌표 계산, 짐벌 제어 테스트는 ROS와 하드웨어 없이 실행됩니다.

```bash
cd person_tracking
pip install numpy pytest
python -m pytest tests --ignore=tests/test_failsafe.py
```

`test_failsafe.py`는 ROS 2, OpenCV, Ultralytics가 설치된 환경이 필요합니다. PX4 SITL 시나리오(정상 비행, 조종사 개입, 임무 노드 강제 종료 등)는 [`run_sitl.sh`](person_tracking/tools/run_sitl.sh)에 있습니다.

## 저장소 구조

```text
person_tracking/       탐지·추적, 좌표 계산, 임무, 짐벌, 대시보드, 녹화
  rs4_person_tracker/  핵심 ROS 2 노드와 알고리즘
  tests/               단위 테스트
  tools/               SITL 시나리오와 점검 도구
px4_ros2_interface/    PX4 상태 수신과 Offboard 메시지 경로 시험
velodyne/              VLP-16 실행 설정
docs/                  개발 기록과 비행 기록
```

모델 가중치는 포함하지 않았습니다. `yolov8n.pt`를 `person_tracking/models/`에 두고 `export_model.py`로 NCNN 모델을 만듭니다. IP와 좌표는 예시 값이므로 환경에 맞게 바꿔야 합니다.

## 현재 한계

- 원형비행은 1차 실기체 검증 단계이며 반복 시험과 오차 측정이 남아 있습니다.
- 움직이는 차량 따라가기(Offboard)는 시뮬레이션 전용으로 잠겨 있습니다.
- YOLO와 동시에 실행하면 LiDAR 점군 처리량이 떨어집니다.
- 대시보드에는 로그인이 없어 같은 네트워크의 누구나 조작할 수 있습니다. **신뢰할 수 있는 격리된 네트워크에서만 실행하세요.**

> **안전:** `start-flight.sh fly`와 `enable_commands:=true`는 실제 기체를 움직일 수 있습니다. 시동과 이륙은 조종사가 직접 합니다.

## 개발 기록

1. [Pixhawk와 Raspberry Pi 5 ROS 2 연결](docs/01_px4_rpi_ros2_setup.md)
2. [Custom ROS 2 PX4 subscriber](docs/02_ros2_px4_subscriber.md)
3. [Offboard 메시지 경로 시험](docs/03_offboard_message_test.md)
4. [Vertex 임무 개발 현황](docs/04_vertex_mission_status.md)
5. [사진·영상 자료 목록](docs/05_media_index.md)
6. [첫 원형비행 실기체 검증](docs/06_field_validation.md)
7. [소스코드 구조와 명령 전달 경로](docs/07_source_code.md)

## 외부 코드와 출처

- DJI RS4 CAN 프로토콜: [ArduPilot mount-djirs2-driver.lua](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/drivers/mount-djirs2-driver.lua), [Jungoari/CAN-RS4](https://github.com/Jungoari/CAN-RS4). Jeongwon Choi가 Python으로 수정·확장한 코드를 바탕으로 했으며, 사용 허락을 확인하지 못해 `dji_protocol.py`는 이 저장소에 포함하지 않았습니다. 이 파일이 없으면 CAN 짐벌 제어는 동작하지 않습니다.
- LiDAR launch 파일: Open Source Robotics Foundation의 기본 launch 파일을 수정했습니다.
- 탐지·추적: [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) (AGPL-3.0)
