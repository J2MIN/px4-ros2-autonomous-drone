#!/usr/bin/env bash
# 설치: sudo bash ~/person_tracking/systemd/install.sh
set -euo pipefail
DIR=$(cd "$(dirname "$0")" && pwd)
install -m 644 "$DIR/80-can0.rules" /etc/udev/rules.d/80-can0.rules
install -m 644 "$DIR/rs4-button.service" /etc/systemd/system/rs4-button.service
udevadm control --reload-rules
systemctl daemon-reload
systemctl enable --now rs4-button.service
# 지금 연결된 can0도 바로 켜기 (이미 켜져 있으면 그대로)
if ip link show can0 >/dev/null 2>&1 && ! ip link show can0 | grep -q "state UP\|,UP"; then
  ip link set can0 type can bitrate 1000000 && ip link set can0 up
fi
systemctl --no-pager status rs4-button.service | head -5
echo "설치 완료: 버튼 로그는 ~/runlogs/button.log"
