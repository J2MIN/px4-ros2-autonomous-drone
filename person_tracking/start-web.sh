#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
# PX4 메시지 정의 (드론 상태 표시용, 없으면 드론 줄만 비활성)
[ -f ~/ros2_px4_ws/install/setup.bash ] && source ~/ros2_px4_ws/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
exec .venv/bin/python web_server.py
