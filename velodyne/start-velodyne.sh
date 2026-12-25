#!/usr/bin/env bash
# Velodyne Puck LITE 드라이버 실행 (라이다 192.168.1.201 <-> eth0 192.168.1.100)
# 토픽: /velodyne_packets, /velodyne_points (PointCloud2, 10Hz), /scan (LaserScan)
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/velodyne/fastdds-lidar.xml"  # 큰 라이다 메시지용 공유 메모리
exec ros2 launch "$HOME/velodyne/vlp16-launch.py" "$@"
