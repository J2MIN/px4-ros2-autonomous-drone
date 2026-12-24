# PX4 Offboard Message Path Test

## 1. 목표

ROS 2에서 생성한 Offboard 제어 메시지가 PX4 방향으로 전달될 수 있는지 검증했다.

이 단계에서는 실내 환경에서의 안전을 고려해 실제 Arm 명령이나 Offboard mode 전환은 수행하지 않았다. 제어 메시지 publish와 DDS endpoint 연결 여부만 확인했다.

## 2. Test Node

`px4_ros2_interface` package에 `offboard_test` node를 작성했다. 소스코드: [`offboard_test.py`](../src/px4_ros2_interface/px4_ros2_interface/offboard_test.py)

이 노드는 다음 토픽을 publish한다.

- `/fmu/in/offboard_control_mode`
- `/fmu/in/trajectory_setpoint`

주기적으로 `OffboardControlMode`와 `TrajectorySetpoint` 메시지를 publish하도록 구성했다.

실행:

```bash
cd ~/ros2_px4_ws
source install/setup.bash
ros2 run px4_ros2_interface offboard_test
```

정상 실행 시 다음과 같은 로그를 확인했다.

```text
Offboard test node started
Publishing OffboardControlMode and TrajectorySetpoint
```

## 3. DDS Endpoint 확인

TrajectorySetpoint topic의 endpoint를 확인했다.

```bash
ros2 topic info -v /fmu/in/trajectory_setpoint
```

확인 결과:

```text
Publisher count: 1
Subscription count: 1
```

ROS 2의 `offboard_test` node가 publisher로 존재하고, PX4 uXRCE-DDS 쪽 subscriber endpoint도 생성된 것을 확인했다.

`/fmu/in/offboard_control_mode` 역시 동일한 방식으로 publisher/subscriber endpoint를 확인했다.

실제 endpoint 확인 결과:

![Trajectory setpoint DDS endpoint](../images/screenshots/03_trajectory_setpoint_endpoint.png)

## 4. 검증된 제어 경로

```text
ROS 2 offboard_test
        │
        ├── OffboardControlMode
        └── TrajectorySetpoint
                 │
                 ▼
        Micro XRCE-DDS Agent
                 │
                 ▼
               PX4
```

## 5. 현재 범위

완료:

- ROS 2 Offboard message publisher 구현
- `OffboardControlMode` publish
- `TrajectorySetpoint` publish
- PX4 방향 DDS subscriber endpoint 확인

아직 수행하지 않음:

- Arm command
- 실제 Offboard mode 전환
- 실제 위치 setpoint 기반 비행
- 실외 비행 검증

실제 Offboard 비행은 GPS 또는 VIO 등 신뢰할 수 있는 local position source를 확보한 뒤 진행할 예정이다.
