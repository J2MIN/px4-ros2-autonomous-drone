# PX4 + ROS 2 Autonomous Drone

PX4 and ROS 2 based autonomous drone development using Pixhawk 5X and Raspberry Pi 5.

Pixhawk 5X와 Raspberry Pi 5를 기반으로 ROS 2 환경에서 자율비행 기능을 개발하는 프로젝트입니다.

<p align="center">
  <img src="images/05_drone_overview.jpg" width="700" alt="Autonomous drone platform">
</p>

현재 Pixhawk와 Raspberry Pi 사이의 UART 통신, uXRCE-DDS 연결, ROS 2에서 PX4 상태 데이터 수신, custom ROS 2 subscriber, Offboard 제어 메시지 publish 경로까지 검증했습니다. Intel RealSense D455의 ROS 2 depth stream도 확인했으며, Velodyne LiDAR는 기존 설정을 복구해 재검증하는 단계입니다.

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
  <img src="images/06_companion_computer_setup.jpg" width="600" alt="Raspberry Pi 5 and Pixhawk setup">
</p>

### Sensor Payload

카메라와 LiDAR를 포함한 센서 payload를 기체 하부에 구성해 VIO, 장애물 회피, 객체 추적 기반 자율비행으로 확장하고 있습니다.

<p align="center">
  <img src="images/07_sensor_payload.jpg" width="600" alt="Drone sensor payload">
</p>

## Software

- PX4
- ROS 2 Jazzy
- Micro XRCE-DDS
- px4_msgs
- Python
- C++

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
- [ ] Velodyne LiDAR 기존 설정 복구 및 ROS 2 재검증
- [ ] 실제 Offboard mode 전환 및 비행 제어
- [ ] VIO 기반 위치 추정
- [ ] 장애물 회피
- [ ] 카메라 기반 객체 추적

> 현재 Offboard 단계는 ROS 2에서 제어 메시지를 publish하고 PX4 측 DDS subscriber endpoint가 생성되는 것까지 검증한 상태입니다. 실제 Arm, Offboard mode 전환 및 비행은 아직 수행하지 않았습니다.

## Development Log

개발 과정과 트러블슈팅 내용은 `docs/` 디렉터리에 정리하고 있습니다.

- [01. Pixhawk 5X와 Raspberry Pi 5 ROS 2 연결](docs/01_px4_rpi_ros2_setup.md)
- [02. Custom ROS 2 PX4 Subscriber](docs/02_ros2_px4_subscriber.md)
- [03. Offboard Message Path Test](docs/03_offboard_message_test.md)

## Result Screenshots

### PX4 ROS 2 Topics

ROS 2에서 PX4의 `/fmu/out` 토픽이 정상적으로 생성되는 것을 확인했습니다.

![PX4 FMU out topics](images/01_px4_fmu_out_topics.png)

### Custom PX4 Subscriber

직접 작성한 ROS 2 subscriber에서 attitude, local position, vehicle status를 실시간으로 수신했습니다.

![Custom ROS 2 PX4 subscriber](images/02_custom_ros2_px4_subscriber.png)

### Offboard Message Endpoint

`/fmu/in/trajectory_setpoint`에서 ROS 2 publisher와 PX4 DDS subscriber endpoint가 모두 생성된 것을 확인했습니다.

![Trajectory setpoint endpoint](images/03_trajectory_setpoint_endpoint.png)

### RealSense D455 Depth Stream

D455 depth topic이 약 28 Hz로 지속적으로 publish되는 것을 확인했습니다.

![RealSense D455 depth stream](images/04_realsense_d455_depth_hz.png)

## Goal

ROS 2에서 카메라와 LiDAR 데이터를 처리하고, PX4 Offboard Control과 결합하여 장애물 회피 및 객체 추적 기반 자율비행 기능을 구현하는 것을 목표로 합니다.
