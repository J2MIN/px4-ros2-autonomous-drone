# Vertex | PX4 + ROS 2 Autonomous Drone

A research hexacopter integrating autonomous mission flight, human-in-the-loop vehicle inspection, and LiDAR/RGB-D data acquisition using PX4 and ROS 2.

Pixhawk 5X와 Raspberry Pi 5를 기반으로 ROS 2 환경에서 자율비행 기능을 개발하는 프로젝트입니다.

<p align="center">
  <img src="images/hero/vertex_overview.jpg" width="700" alt="Autonomous drone platform">
</p>

Vertex는 UBICOMP Lab의 연구용 12S 헥사 드론 프로젝트입니다. 사전 설정 경로를 비행하며 차량을 탐지하고, 운영자의 승인에 따라 차량 중심 원형비행과 멀티센서 데이터 수집을 수행합니다.

## Current Mission Workflow

```mermaid
flowchart TD
    A[Autonomous mission flight] --> B[Vehicle detection]
    B --> C[Dashboard approval request]
    C --> D[Operator approval]
    D --> E[Target coordinate estimation]
    E --> F[Target-centric orbit flight]
    F --> G[LiDAR and RGB-D data acquisition]
```

운영자의 승인이 차량 중심 비행으로 전환하기 위한 조건입니다. 좌표 계산과 PX4 명령 전달 경로는 [Source Code](docs/06_source_code.md)에 소스코드 기준으로 정리했습니다. 실기체 정확도는 아직 검증되지 않았습니다.

## System Architecture

```text
Pixhawk 5X
    │
    │ TELEM2 / UART
    ▼
USB-to-TTL
    │
    ▼
Raspberry Pi 5
    │
    ├── Micro XRCE-DDS Agent
    │
    └── ROS 2 Jazzy
          │
          ├── px4_msgs
          ├── px4_ros2_interface
          │     ├── PX4 state subscriber
          │     └── Offboard setpoint publisher
          │
          ├── Intel RealSense D455
          └── Velodyne LiDAR
```

## Hardware

- Pixhawk 5X
- Raspberry Pi 5
- USB-to-TTL adapter
- Intel RealSense D455
- Velodyne LiDAR

### Companion Computer & Flight Controller

Raspberry Pi 5를 companion computer로 사용하고 Pixhawk 5X의 TELEM2와 USB-to-TTL을 통해 연결했습니다.

<p align="center">
  <img src="images/hardware/06_companion_computer_setup.jpg" width="600" alt="Raspberry Pi 5 and Pixhawk setup">
</p>

### Sensor Payload

카메라와 LiDAR를 포함한 센서 payload를 기체 하부에 구성해 VIO, 장애물 회피, 객체 추적 기반 자율비행으로 확장하고 있습니다.

<p align="center">
  <img src="images/hardware/07_sensor_payload.jpg" width="600" alt="Drone sensor payload">
</p>

## Software

- PX4
- ROS 2 Jazzy
- Micro XRCE-DDS
- px4_msgs
- Python
- C++

## Source Code

Raspberry Pi에서 사용하는 코드의 공개용 사본입니다. 구조, 제외 항목, 비행 전 주의점은 [Source Code 문서](docs/06_source_code.md)에 있습니다.

- [`src/person_tracking/`](src/person_tracking): 차량 탐지, 짐벌 제어, 웹 대시보드, 미션, 녹화
- [`src/px4_ros2_interface/`](src/px4_ros2_interface): PX4 subscriber와 Offboard 메시지 시험
- [`src/velodyne/`](src/velodyne): Velodyne 실행 스크립트와 설정

> 웹 대시보드에는 인증이 없습니다. 운영자만 접속하는 분리된 네트워크에서만 사용하세요.

## Progress

- [x] Pixhawk TELEM2와 Raspberry Pi UART 연결
- [x] MAVLink 통신 확인
- [x] uXRCE-DDS 통신 구성
- [x] ROS 2에서 PX4 `/fmu/in`, `/fmu/out` 토픽 확인
- [x] px4_msgs workspace 구성 및 PX4 데이터 수신
- [x] custom ROS 2 subscriber 구현
- [x] PX4 상태 데이터 실시간 수신
- [x] OffboardControlMode publish
- [x] TrajectorySetpoint publish
- [x] ROS 2 → PX4 DDS endpoint 확인
- [x] RealSense D455 ROS 2 depth stream 확인
- [x] Velodyne VLP-16 ROS 2 데이터 수신 재검증
- [x] 자동 경로비행 및 차량 탐지 구현
- [x] 웹 대시보드 승인 요청 및 처리 구현
- [x] 차량 좌표 계산 및 차량 중심 원형비행 구현
- [x] LiDAR 및 D455 데이터 수집 구현
- [x] 웹 대시보드 systemd 자동 실행 설정
- [x] 1차 차량 중심 원형비행 실기체 검증
- [ ] 전체 시나리오 반복 검증 결과 및 비행 로그 정리
- [ ] YOLO와 PointCloud 동시 처리 성능 최적화
- [ ] VIO 기반 위치 추정
- [ ] 장애물 회피
- [ ] 객체 추적 성능 및 적용 범위 검증

> 2026-12-24 기준 최신 기능 구현 현황은 개발자 보고에 근거합니다. 제어 방식은 [소스코드](docs/06_source_code.md)로 확인했으며, 전체 통합 시나리오의 실기체 검증 범위는 아직 별도 로그 검토가 필요합니다. 기존 Offboard 메시지 경로 검증 기록은 아래 기술 문서에 보존합니다.

## Development Log

개발 과정과 트러블슈팅 내용은 `docs/` 디렉터리에 정리하고 있습니다.

- [01. Pixhawk 5X와 Raspberry Pi 5 ROS 2 연결](docs/01_px4_rpi_ros2_setup.md)
- [02. Custom ROS 2 PX4 Subscriber](docs/02_ros2_px4_subscriber.md)
- [03. Offboard Message Path Test](docs/03_offboard_message_test.md)
- [04. Vertex Mission Development Status](docs/04_vertex_mission_status.md)
- [05. Media Index](docs/05_media_index.md)
- [06. Source Code](docs/06_source_code.md)

## Result Screenshots

### PX4 ROS 2 Topics

ROS 2에서 PX4의 `/fmu/out` 토픽이 정상적으로 생성되는 것을 확인했습니다.

![PX4 FMU out topics](images/screenshots/01_px4_fmu_out_topics.png)

### Custom PX4 Subscriber

직접 작성한 ROS 2 subscriber에서 attitude, local position, vehicle status를 실시간으로 수신했습니다.

![Custom ROS 2 PX4 subscriber](images/screenshots/02_custom_ros2_px4_subscriber.png)

### Offboard Message Endpoint

`/fmu/in/trajectory_setpoint`에서 ROS 2 publisher와 PX4 DDS subscriber endpoint가 모두 생성된 것을 확인했습니다.

![Trajectory setpoint endpoint](images/screenshots/03_trajectory_setpoint_endpoint.png)

### RealSense D455 Depth Stream

D455 depth topic이 약 28 Hz로 지속적으로 publish되는 것을 확인했습니다.

![RealSense D455 depth stream](images/screenshots/04_realsense_d455_depth_hz.png)


### First field validation

2026-12-24 차량 중심 1차 원형비행을 실기체에서 완료했습니다. 승인 시점을 0초로 기준으로 약 69초 동안 원형비행을 수행했고, 짐벌은 정면·수평(0°)으로 유지했습니다. 상세한 검증 범위와 미완료 정량 지표는 [Vertex mission status](docs/04_vertex_mission_status.md)에 정리했습니다.

## Media

사진과 영상 자료 목록은 [Media Index](docs/05_media_index.md)에서 관리합니다. 현재 저장소에는 기술 검증 스크린샷과 기체 사진이 포함되어 있으며, 영상 원본과 MCAP 녹화는 별도 저장을 전제로 합니다.

## Goal

운영자 승인 기반의 차량 중심 자율비행 및 멀티센서 데이터 수집 시스템을 검증하고, 센서 동시 처리 성능과 비행 안정성을 개선하는 것을 목표로 합니다.

최신 개발 기록: [Vertex development status](docs/04_vertex_mission_status.md).


## Dashboard and recording evidence

The Raspberry Pi web dashboard currently exposes:

- D455 RGB stream at 640×480 with YOLOv8n + ByteTrack
- Velodyne Puck LITE visualization and start/stop control
- Vehicle localization, approval, orbit-flight, follow, return, and hold controls
- RGB, depth, LiDAR, and drone-attitude recording to MCAP

Several recordings were visible on the dashboard on 2026-12-24, including a 6:30 session with 5,499 color frames, 5,367 depth frames, 3,733 LiDAR frames, and drone-attitude data. Details and evidence boundaries are documented in [docs/04_vertex_mission_status.md](docs/04_vertex_mission_status.md).

> The dashboard observation confirms the integrated UI and recording outputs. It does not by itself prove the internal coordinate-transformation algorithm or every flight-control branch. The source-level behavior is documented in [docs/06_source_code.md](docs/06_source_code.md); its accuracy in flight still requires flight-log review.
