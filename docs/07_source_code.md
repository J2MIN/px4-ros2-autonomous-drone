# 07. Source Code (비행 소스코드)

Raspberry Pi 5에서 사용 중인 소스코드의 공개용 사본과 그 구조를 정리한다.

- 복사 시점: 2026-12-24
- 복사 방법: Raspberry Pi에서는 읽기만 했고, 복사 직후 원본과 SHA-256 일치를 확인했다.
- 이 저장소의 코드는 **참고용 사본**이다. Raspberry Pi에서 실행 중인 코드와 자동으로 동기화되지 않는다.

## 1. 상태 구분

| 항목 | 상태 |
|---|---|
| 소스코드를 저장소에 추가 | 구현 완료 |
| ROS 없이 실행 가능한 단위 시험 (unit test) 121개 통과 | 로그로 확인 |
| `tests/test_failsafe.py` 8개 | ROS 모듈을 mock으로 대체해 통과. 실제 ROS 2 환경에서는 아직 검증되지 않음 |
| 저장소 사본을 이용한 `colcon build`, Raspberry Pi 실행 | 아직 검증되지 않음 |
| 아래 4~6절의 동작 | 소스코드로 확인. 실기체 정확도는 아직 검증되지 않음 |

## 2. 폴더 구조와 원본 위치

| 저장소 경로 | Raspberry Pi 원본 | 내용 | 원본 버전 |
|---|---|---|---|
| [`person_tracking/`](../person_tracking) | `~/person_tracking` | 차량 탐지, 짐벌 제어, 웹 대시보드, 미션, 녹화 | `master` `eb5ab2a` |
| [`px4_ros2_interface/`](../px4_ros2_interface) | `~/ros2_px4_ws/src/px4_ros2_interface` | PX4 subscriber, Offboard 메시지 시험 노드 | commit 없음 |
| [`velodyne/`](../velodyne) | `~/velodyne` | Velodyne 실행 스크립트와 설정 | commit 없음 |

`px4_msgs`는 포함하지 않았다. Raspberry Pi에서는 `release/1.17` branch의 `86d8239`를 사용한다.

대시보드 화면은 `lidar/start-velodyne.sh`를 안내하지만, Raspberry Pi의 실제 경로는 `~/velodyne/start-velodyne.sh`이다.

## 3. 주요 파일

| 파일 | 역할 |
|---|---|
| [`rs4_person_tracker/node.py`](../person_tracking/rs4_person_tracker/node.py) | YOLOv8n + ByteTrack 탐지·추적, 짐벌 제어. 기본 탐지 대상은 COCO class 2, 3, 5, 7(차량류) |
| [`rs4_person_tracker/geolocate.py`](../person_tracking/rs4_person_tracker/geolocate.py) | 영상 픽셀에서 차량 지면 좌표 계산 |
| [`rs4_person_tracker/target_mission.py`](../person_tracking/rs4_person_tracker/target_mission.py) | 승인, 원형비행, 따라가기, 임무 복귀 판단과 PX4 명령 전송 |
| [`web_server.py`](../person_tracking/web_server.py), [`web/`](../person_tracking/web) | 웹 대시보드 (HTTP 8080) |
| [`recorder.py`](../person_tracking/recorder.py) | RGB, depth, LiDAR, 드론 자세를 MCAP으로 녹화 |
| [`start-flight.sh`](../person_tracking/start-flight.sh) | 비행 준비 프로그램 실행과 상태 점검 |
| [`tools/run_sitl.sh`](../person_tracking/tools/run_sitl.sh) | PX4 SITL 시나리오 시험 |
| [`px4_subscriber.py`](../px4_ros2_interface/px4_ros2_interface/px4_subscriber.py) | PX4 상태 구독 전용 |
| [`offboard_test.py`](../px4_ros2_interface/px4_ros2_interface/offboard_test.py) | Offboard 메시지 publish 시험 |
| [`start-velodyne.sh`](../velodyne/start-velodyne.sh) | Velodyne driver, PointCloud, LaserScan 노드 실행 |

`person_tracking/README.md`는 초기 사람 추적 기능을 기준으로 쓰여 있어 현재 차량 미션과 다른 부분이 있다.

## 4. 차량 좌표 계산 (소스코드로 확인)

`geolocate.py`와 `target_mission.py`의 `process()` 기준이다.

1. 카메라 내부 파라미터와 `plumb_bob` 왜곡을 이용해 차량 상자 중심 픽셀을 방향 벡터(ray)로 바꾼다.
2. 촬영 시각에 맞춰 드론 위치·heading과 짐벌 각도를 선형 보간한다.
3. heading + 짐벌 yaw, 짐벌 pitch·roll, 카메라 장착 보정각으로 회전해 NED(북, 동, 아래) 좌표계의 방향을 구한다.
4. 지면에서 `target_height`(기본 0.75 m) 위의 수평면과 만나는 점을 차량 위치로 본다. 하향각이 25도보다 작으면 계산하지 않는다.
5. 표본의 중앙값을 사용한다. 기본 20개 이상이고 표본의 80%가 반경 2 m 안에 있을 때 후보로 등록한다.
6. PX4 local position의 기준점(`ref_lat`, `ref_lon`)으로 위경도로 변환한다.

지면이 평평하다고 가정한다. 실제 좌표 오차는 아직 검증되지 않았다.

## 5. 승인 이후 PX4 명령 전달 경로 (소스코드로 확인)

```text
웹 대시보드 승인 버튼
  → POST /api/target
  → web_server.py
  → /target_mission/cmd  (std_msgs/String, JSON)
  → target_mission.py    (승인 조건 검사)
  → /fmu/in/vehicle_command  (px4_msgs/VehicleCommand)
  → Micro XRCE-DDS Agent → PX4
```

- 원형비행은 Offboard setpoint가 아니라 MAVLink `MAV_CMD_DO_ORBIT`(34) 명령으로 PX4의 Orbit mode를 요청한다.
- 정지(Hold)와 임무 복귀(Mission)는 `VEHICLE_CMD_SET_NAV_STATE`(100001)로 요청한다.
- 따라가기만 Offboard mode를 쓰며 `/fmu/in/offboard_control_mode`와 `/fmu/in/trajectory_setpoint`를 publish한다. `allow_follow`가 기본 `false`라서 잠겨 있다.
- 승인 경로는 두 가지다. 웹 버튼 외에 조종기 `aux1` 스위치를 낮음에서 높음으로 올려도 승인된다(`rc_approve` 기본 `true`).
- 승인할 때 시동, 비행 모드, failsafe, GPS 3D fix, 위치·heading 유효성, 조종기 연결, 시각 일치, 배터리 40% 이상, 높이 4~20 m, 거리 60 m 이내를 검사한다.
- 이 코드에는 시동(Arm)이나 이륙 명령을 보내는 미션 동작이 없다.

## 6. 비행 전에 알아야 할 점

> 아래 내용은 소스코드 검토 결과이며, 실제 기체에서 재현하지 않았다.

- **대시보드에 인증이 없다.** `web_server.py`는 모든 네트워크 인터페이스의 8080 포트에서 접속을 받으며 PIN을 확인하지 않는다. `target_mission.py` 첫 주석의 "PIN으로 켬"은 현재 코드와 다르다.
- **"좌표 계산만" 모드는 잠금이 아니다.** `start-flight.sh`를 `fly` 없이 실행해도 대시보드에서 「원형 비행」 기능을 켤 수 있다. 그 뒤 승인 조건을 통과하면 PX4에 명령이 전송된다.
- 원형비행 기능과 「발견하면 멈춤」이 모두 켜져 있으면, 차량을 발견했을 때 승인 전에 Hold 명령이 전송될 수 있다(`auto_pause` 기본 `true`).

사전 점검:

- 프로펠러 분리 상태에서 먼저 시험한다.
- 대시보드는 운영자만 접속하는 분리된 네트워크에서 사용하고, 외부에 공개하거나 port forwarding하지 않는다.
- 비행 전 `start-flight.sh`의 모든 항목이 `O`인지 확인하고, 조종기로 즉시 모드를 바꿀 수 있는지 확인한다.

중단 조건:

- 조종기 연결 끊김, failsafe, GPS·heading 불확실, 드론 정보 끊김, 예상과 다른 궤적이 나타나면 조종기로 모드를 바꿔 중단한다.

## 7. 실행 위치와 선행 명령

아래 명령은 Raspberry Pi의 원본 경로 기준이다. `px4_subscriber`는 상태를 읽기만 한다.

```bash
cd ~/ros2_px4_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select px4_msgs px4_ros2_interface
source install/setup.bash
ros2 run px4_ros2_interface px4_subscriber
```

LiDAR 실행. 스크립트 안에서 `/opt/ros/jazzy/setup.bash`를 source한다.

```bash
cd ~/velodyne
bash start-velodyne.sh
```

`offboard_test`, `start-flight.sh fly`, `enable_commands:=true`는 기체를 움직일 수 있다. 6절의 점검을 마치고 비행 승인을 받은 뒤에만 실행한다.

ROS 없이 가능한 단위 시험은 저장소에서 실행한다. ROS source는 필요 없고 `numpy`와 `pytest`만 필요하다.

```bash
cd person_tracking
PYTHONPATH=. python3 -m pytest tests --ignore tests/test_failsafe.py
```

## 8. 공개본에서 바꾼 값

탐지, 좌표 계산, 미션 판단 로직은 바꾸지 않았다. 바꾼 값은 다음과 같다.

| 파일 | 바꾼 내용 |
|---|---|
| `velodyne/` | LiDAR와 유선 네트워크 IP를 예시 주소(`192.168.1.x`)로 변경. **실행 전에 실제 IP로 수정 필요** |
| `person_tracking/web_server.py`, `person_tracking/README.md` | 안내 문구의 내부 IP |
| `person_tracking/web_server.py`, `rs4_person_tracker/target_mission.py` | 주석의 개인 이름 |
| `person_tracking/web/index.html`, `tests/`, `tools/center_check.py` | 호스트명과 예시 GPS 좌표 |
| `px4_ros2_interface/setup.py`, `package.xml` | maintainer와 설명 |
| `start.sh`, `start-web.sh`, `systemd/` | 고정된 계정 경로를 설치 위치와 실행 계정에 맞게 변경. Raspberry Pi에서는 아직 검증되지 않음 |

## 9. 제외한 항목

- 비밀 파일(`mission_pin.txt`, 내용을 열지 않음)
- 녹화·비행 데이터, 로그, 이미지, 검증 결과 JSON
- 모델 가중치(`yolov8n.pt`, NCNN `.bin`, `.param`). 없으면 차량 탐지를 실행할 수 없다.
- 장비별 설정(`measurements.json`, `orbit_settings.json`)
- 외부 코드 `dji_protocol.py`(사용 허락 미확인). 없으면 CAN 짐벌 제어를 실행할 수 없다.
- 이전 버전 제어 코드 `control-before-smoothing.py`
- 백업(`*.bak*`), `.git`, `.venv`, cache, build 산출물

## 10. 라이선스와 출처

이 저장소에는 아직 LICENSE가 없다. 정하기 전에 다음 출처를 검토해야 한다.

- `dji_protocol.py`: ArduPilot `mount-djirs2-driver.lua`(MIT) 기반의 외부 코드이며 이 저장소에는 포함하지 않았다.
- `vlp16-launch.py`: Open Source Robotics Foundation의 BSD 표시를 보존했다.
- Ultralytics YOLOv8n: AGPL-3.0 또는 상용 라이선스.
- [CAN-RS4](https://github.com/Jungoari/CAN-RS4): 위 파일의 출처. 저장소에 라이선스 파일이 없어 사용 허락 확인이 필요하다.
