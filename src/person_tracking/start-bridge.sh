#!/usr/bin/env bash
# MAVLink 짐벌 브리지 실행 (PX4 ↔ RS4). 추가 인자는 ROS 파라미터로 전달
#   기본: 파이 GPIO UART(/dev/ttyAMA0, 921600)
#   배선 없이 시험: ./start-bridge.sh --ros-args -p mavlink_url:=udpin:127.0.0.1:14560
set -eo pipefail
source /opt/ros/jazzy/setup.bash
# 스크립트가 있는 폴더(레포의 person_tracking/) 기준으로 실행
cd "$(dirname "$(readlink -f "$0")")"
export PYTHONUNBUFFERED=1
exec .venv/bin/python -m rs4_person_tracker.mavlink_bridge "$@"
