#!/usr/bin/env bash
# 비행 준비를 한 번에: 드론 연결 → 카메라 → 추적기 → 웹 → 임무 노드를 켜고 비행 가능 여부를 표시
#   bash start-flight.sh        좌표 계산만 (드론에 명령을 보내지 않음, 기본)
#   bash start-flight.sh fly    승인하면 드론에 원형 비행 명령을 보냄
# 이륙·시동은 하지 않음. 시동과 임무 시작은 조종사가 함
set -o pipefail
MODE=${1:-watch}; case $MODE in watch|fly) ;; *) echo "사용법: bash start-flight.sh [fly]"; exit 2;; esac
cd "$(dirname "$(readlink -f "$0")")"; L=~/runlogs; mkdir -p $L
on() { pgrep -f "$1" >/dev/null; }
bg() { local log=$1; shift; setsid nohup "$@" >> "$L/$log" 2>&1 < /dev/null & }
state() { curl -s -m 3 localhost:8080/api/state; }
TRACKER='^.venv/bin/python -m rs4_person_tracker.node'; MISSION='^.venv/bin/python -m rs4_person_tracker.target_mission'
# 비행 중에 프로그램을 다시 켜면 위험하므로 시동이 켜져 있으면 멈춤
if state | python3 -c "import sys,json;sys.exit(0 if (json.load(sys.stdin).get('drone') or {}).get('armed') else 1)" 2>/dev/null; then echo "시동이 켜져 있어 중단합니다. 시동을 끄고 다시 실행하세요"; exit 1; fi
on '^MicroXRCEAgent serial' || { echo "드론 연결 켜기"; bg xrce.log MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600; }
on '[r]ealsense2_camera_node' || { echo "카메라 켜기"; bg camera.log bash ~/realsense/start-ros2-camera.sh; sleep 8; }
on '^/opt/ros/jazzy/lib/velodyne_driver/velodyne_driver_node' || { echo "라이다 켜기"; bg velodyne.log bash ~/velodyne/start-velodyne.sh; }
# 짐벌 각도를 내보내지 않는 추적기(gimbal_pose_hz 없음)는 좌표 계산에 쓸 수 없으므로 다시 켬
if on "$TRACKER" && ! on "$TRACKER.*gimbal_pose_hz"; then pkill -TERM -f "$TRACKER"; sleep 3; fi
on "$TRACKER" || { echo "추적기 켜기"; bg tracker.log bash start.sh --ros-args -p enable_gimbal:=false -p image_rotate_180:=true -p gimbal_pose_hz:=10.0; }
on '^.venv/bin/python web_server.py' || { echo "웹 켜기"; bg web.log bash start-web.sh; }
pkill -TERM -f "$MISSION"; sleep 2
if [ $MODE = fly ]; then bg mission.log bash start-mission.sh --ros-args -p enable_commands:=true; else bg mission.log bash start-mission.sh; fi
echo "확인 중..."
for _ in $(seq 20); do sleep 1; state | grep -q '"connected": true' && on "$MISSION" && break; done; sleep 4
# 라이다는 요청이 있을 때만 웹 서버가 구독하므로 몇 번 물어봄
LIDAR=0; for _ in $(seq 15); do [ "$(curl -s -m 2 -o /dev/null -w '%{http_code}' localhost:8080/api/lidar.bin)" = 200 ] && { LIDAR=1; break; }; sleep 1; done; export LIDAR
state | python3 -c "
import sys, json, os
s = json.load(sys.stdin); d, m = s.get('drone') or {}, s.get('mission') or {}
g, b = d.get('gps') or {}, d.get('battery') or {}
G, age = s.get('gimbal') or {}, s.get('image_age_s')
rows = [('카메라 영상', age is not None and age < 2), ('짐벌 연결', (G.get('pitch') is not None or G.get('enabled')) and not G.get('fault')), ('라이다 데이터', os.environ.get('LIDAR') == '1'), ('드론 연결', d.get('connected')), ('임무 프로그램', bool(m)), (f\"배터리 {b.get('pct', 0):.0f}% (40% 이상)\", b.get('pct', 0) >= 40),
        (f\"GPS 3D (위성 {g.get('sats', 0)}개)\", g.get('fix', 0) >= 3), ('PX4 비행 전 점검', d.get('preflight')), ('페일세이프 없음', d.get('failsafe') is False)]
rows += [(f, False) for f in d.get('flags', [])]
for name, ok in rows: print(' O ' if ok else ' X ', name)
print('드론 명령:', '켜짐 - 승인하면 드론이 움직입니다' if m.get('commands') else '꺼짐 - 좌표 계산만', '| 원형 비행: 반경 {radius:g} m, {speed:g} m/s, {laps}바퀴, {0} 방향'.format('시계' if (m.get('orbit') or {}).get('clockwise') else '반시계', **m['orbit']) if m.get('orbit') else '')
print('=> 비행 전 항목 통과' if all(ok for _, ok in rows) else '=> 아직 비행하면 안 됩니다 (X 항목 확인)')"
echo "화면: http://$(ip -4 -o addr show wlan0 | awk '{print $4}' | cut -d/ -f1):8080  (또는 http://$(hostname).local:8080)"
