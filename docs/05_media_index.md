# Media Index

Vertex 프로젝트의 사진과 영상 자료를 한 곳에서 관리하기 위한 인덱스다.

## Repository media inventory

### Technical verification screenshots

| File | Used in | Purpose |
|---|---|---|
| [01_px4_fmu_out_topics.png](../images/screenshots/01_px4_fmu_out_topics.png) | README | PX4 /fmu/out topic 확인 |
| [02_custom_ros2_px4_subscriber.png](../images/screenshots/02_custom_ros2_px4_subscriber.png) | README, 02 문서 | Custom ROS 2 subscriber 실행 결과 |
| [03_trajectory_setpoint_endpoint.png](../images/screenshots/03_trajectory_setpoint_endpoint.png) | README, 03 문서 | Offboard DDS endpoint 확인 |
| [04_realsense_d455_depth_hz.png](../images/screenshots/04_realsense_d455_depth_hz.png) | README | RealSense D455 depth stream 확인 |

### Hardware photographs

| File | Used in | Purpose |
|---|---|---|
| [05_drone_overview.jpg](../images/hardware/05_drone_overview.jpg) | 현재 README 직접 사용 없음 | 기존 기체 전체 사진 |
| [06_companion_computer_setup.jpg](../images/hardware/06_companion_computer_setup.jpg) | README | Raspberry Pi 5와 Pixhawk 연결 구성 |
| [07_sensor_payload.jpg](../images/hardware/07_sensor_payload.jpg) | README | D455와 Velodyne 센서 payload |
| [20261224_140837.jpg](../images/hero/vertex_overview.jpg) | README 메인 이미지 | 2026-12-24 촬영 최신 기체 전체 사진 |

## Video status

현재 저장소에는 mp4, mov, webm 영상 파일이 없다.

대시보드에서 생성된 MCAP 녹화 파일은 GitHub에 직접 올리지 않는다. 용량과 바이너리 데이터 특성을 고려해 다음 방식으로 관리하는 것이 적절하다.

1. GitHub에는 짧은 시연 영상 또는 YouTube/Loom 링크만 기록한다.
2. 원본 MCAP과 전체 비행 영상은 별도 저장소나 외장 디스크에 보관한다.
3. README에는 대표 시연 영상 1~2개만 노출한다.
4. 각 영상에는 촬영일, 미션 단계, 기체 상태를 함께 기록한다.

## Recommended media naming

새로운 자료는 다음 규칙을 사용한다.

- 사진: YYYYMMDD_subject_view.ext
- 영상: YYYYMMDD_mission_stage.ext
- 예시: 20261224_vertex_overview.jpg
- 예시: 20261224_vehicle_detection_orbit.mp4

현재 파일은 기존 링크를 보존하기 위해 그대로 유지했다. 추후 사진을 하위 폴더로 이동하거나 이름을 일괄 변경할 때는 README와 모든 docs의 링크를 함께 갱신해야 한다.
