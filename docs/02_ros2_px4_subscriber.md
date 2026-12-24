# Custom ROS 2 PX4 Subscriber

## 1. 목표

PX4의 상태 데이터를 `ros2 topic echo`로 확인하는 단계에서 더 나아가, 직접 작성한 ROS 2 노드에서 여러 PX4 토픽을 동시에 subscribe하는 환경을 구성했다.

사용한 custom package는 다음과 같다.

```text
px4_ros2_interface
```

소스코드: [`px4_subscriber.py`](../src/px4_ros2_interface/px4_ros2_interface/px4_subscriber.py)

## 2. 구독한 PX4 토픽

subscriber node에서 다음 데이터를 수신하도록 구성했다.

- `/fmu/out/vehicle_attitude`
- `/fmu/out/vehicle_local_position_v1`
- `/fmu/out/vehicle_status_v1`

각 토픽은 `px4_msgs`의 메시지 타입을 사용한다.

## 3. 초기 문제: QoS incompatibility

처음 subscriber를 실행했을 때 다음과 같은 경고가 발생했다.

```text
offering incompatible QoS
Last incompatible policy: RELIABILITY
```

PX4 DDS publisher와 ROS 2 subscriber의 Reliability 정책이 맞지 않아 토픽은 보이지만 실제 메시지는 수신되지 않았다.

## 4. 해결

PX4 상태 데이터 수신에는 ROS 2의 sensor data QoS profile을 사용하도록 수정했다.

```python
from rclpy.qos import qos_profile_sensor_data
```

각 subscription에 `qos_profile_sensor_data`를 적용한 뒤 정상적으로 데이터를 수신할 수 있었다.

## 5. 빌드 및 실행

```bash
cd ~/ros2_px4_ws
colcon build --packages-select px4_ros2_interface
source install/setup.bash
ros2 run px4_ros2_interface px4_subscriber
```

정상 실행 시 다음과 같이 자세, local position, vehicle status가 출력됐다.

```text
Attitude q: [...]
Local Position x=0.10, y=1.22, z=-1.91
Nav state: 4, Arming state: 1
```

실제 실행 결과:

![Custom ROS 2 PX4 subscriber](../images/screenshots/02_custom_ros2_px4_subscriber.png)

## 6. 결과

이 단계에서 다음을 확인했다.

- custom ROS 2 package 빌드 및 실행
- PX4 attitude 실시간 수신
- PX4 local position 실시간 수신
- PX4 vehicle status 실시간 수신
- PX4 DDS topic에 맞는 QoS 설정 적용

이를 통해 이후 Offboard Control, 센서 융합, 자율비행 로직에서 PX4 상태 데이터를 직접 사용할 수 있는 기반을 구성했다.
