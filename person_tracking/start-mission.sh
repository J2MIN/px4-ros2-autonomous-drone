#!/usr/bin/env bash
# 차량 좌표 계산·원형 비행 임무 노드. 기본은 좌표 계산만 하고 드론에 명령을 보내지 않음
#   명령 켜기(시뮬레이션·비행 시험): ./start-mission.sh --ros-args -p enable_commands:=true
# 추적기는 -p gimbal_pose_hz:=10.0 옵션과 함께 실행해야 함
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
export PYTHONUNBUFFERED=1
# 카메라 장착 각도 보정 yaw pitch roll (도). 2026-12-24 지상 실측 24개로 계산. 카메라를 다시 달면 /measure에서 새로 측정
read -r MY MP MR <<< "${MOUNT:--2.79 0.48 1.31}"
exec .venv/bin/python -m rs4_person_tracker.target_mission "$@" --ros-args -p mount_yaw:=$(printf %.3f $MY) -p mount_pitch:=$(printf %.3f $MP) -p mount_roll:=$(printf %.3f $MR) -p orbit_file:="${ORBIT_FILE:-$PWD/orbit_settings.json}"
