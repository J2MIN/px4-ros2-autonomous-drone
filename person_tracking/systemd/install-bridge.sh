#!/usr/bin/env bash
# 설치: sudo bash person_tracking/systemd/install-bridge.sh   (서비스를 실행할 계정으로 로그인한 상태에서 sudo)
# MAVLink 짐벌 브리지를 부팅 시 자동 실행. 브리지가 CAN을 독점하므로
# 추적 노드는 -p gimbal_backend:=mavlink 로 실행해야 합니다 (CAN 직접 제어와 동시 사용 금지).
set -euo pipefail
DIR=$(cd "$(dirname "$0")" && pwd)
RUN_USER="${SUDO_USER:-$(id -un)}"
RUN_HOME=$(getent passwd "$RUN_USER" | cut -d: -f6)
TRACKING=$(cd "$DIR/.." && pwd)
# UART 장치 접근 권한 (dialout 그룹)
usermod -aG dialout "$RUN_USER"
sed -e "s|@USER@|$RUN_USER|g" -e "s|@HOME@|$RUN_HOME|g" -e "s|@TRACKING@|$TRACKING|g" \
  "$DIR/gimbal-bridge.service" > /etc/systemd/system/gimbal-bridge.service
chmod 644 /etc/systemd/system/gimbal-bridge.service
systemctl daemon-reload
systemctl enable --now gimbal-bridge.service
systemctl --no-pager status gimbal-bridge.service | head -5
echo "설치 완료: 브리지 로그는 ~/runlogs/bridge.log"
