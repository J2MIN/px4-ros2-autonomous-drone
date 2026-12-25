#!/usr/bin/env bash
# 설치: sudo bash ~/person_tracking/systemd/install-poweroff.sh
# 웹 화면 「전원 끄기」 버튼이 동작하도록 systemctl poweroff 하나만 비밀번호 없이 허용
set -euo pipefail
DIR=$(cd "$(dirname "$0")" && pwd)
RUN_USER="${SUDO_USER:-$(id -un)}"
TMP=$(mktemp); trap 'rm -f "$TMP"' EXIT
sed "s|@USER@|$RUN_USER|g" "$DIR/rs4-poweroff.sudoers" > "$TMP"
visudo -cf "$TMP"
install -m 440 -o root -g root "$TMP" /etc/sudoers.d/rs4-poweroff
visudo -c
echo "설치 완료: 웹 화면의 전원 끄기 버튼을 쓸 수 있어요."
