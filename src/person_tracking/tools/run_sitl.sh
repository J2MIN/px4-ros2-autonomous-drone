#!/usr/bin/env bash
# SITL 통합 시험 (라즈베리파이 안에서 실행): bash tools/run_sitl.sh normal|orbitset|point|pause|pausedismiss|aux|takeover|kill|follow|followlost|followtake|followkill
# 실제 드론과 분리된 ROS 도메인 42 사용, 시험 중 실제 드론 연결은 끔. 시뮬레이터: ~/px4_sitl/src (PX4 1.17)
set -o pipefail
KIND=${1:-normal}; cd "$(dirname "$(readlink -f "$0")")/.."; B=~/px4_sitl/src/build/px4_sitl_default; O=/tmp/sitl; mkdir -p $O; rm -f /tmp/sitl_aux $O/out.log
if pgrep -f "^MicroXRCEAgent serial" >/dev/null; then echo "실제 드론 연결(MicroXRCEAgent serial)을 먼저 끄세요"; exit 2; fi
source /opt/ros/jazzy/setup.bash; source ~/ros2_px4_ws/install/setup.bash; export ROS_DOMAIN_ID=42 PYTHONUNBUFFERED=1
# 시뮬레이터의 가상 센서가 끊기지 않게, CPU를 많이 쓰는 실제 추적기를 시험 동안 일시정지
TRACKER=$(pgrep -f '^.venv/bin/python -m rs4_person_tracker.node'); [ -n "$TRACKER" ] && kill -STOP $TRACKER
PIDS=(); trap '[ -n "$TRACKER" ] && kill -CONT $TRACKER; rm -f /tmp/sitl_aux; kill ${PIDS[@]} 2>/dev/null; sleep 1; kill -KILL ${PIDS[@]} 2>/dev/null; pkill -KILL -f "^.venv/bin/python -m rs4_person_tracker.target_mission .*sitl"' EXIT
MicroXRCEAgent udp4 -p 8888 > $O/agent.log 2>&1 & PIDS+=($!)
FAKE_KIND=$KIND .venv/bin/python tools/fake_target.py > $O/fake.log 2>&1 & PIDS+=($!)
ORBIT_FILE=none MOUNT="0 0 0" bash start-mission.sh --ros-args -r __node:=sitl_target_mission -p enable_commands:=true -p allow_follow:=true -p max_lag:=0.6 -p auto_pause:=$([[ $KIND == pause* ]] && echo true || echo false) > $O/mission.log 2>&1 & PIDS+=($!)
rm -rf $O/rootfs; mkdir -p $O/rootfs
(cd $O/rootfs && PX4_SIM_MODEL=sihsim_hex exec $B/bin/px4 -d -w $O/rootfs $B/etc) > $O/px4.log 2>&1 & PIDS+=($!)
.venv/bin/python tools/sitl_fly.py > $O/fly.log 2>&1 & PIDS+=($!)
if [ "$KIND" = aux ]; then (until grep -q "스위치 대기" $O/out.log 2>/dev/null; do sleep 1; done; touch /tmp/sitl_aux) & PIDS+=($!); fi
.venv/bin/python tools/sitl_scenario.py "$KIND" 2>&1 | tee $O/out.log; RC=${PIPESTATUS[0]}
echo "-- 비행"; tail -5 $O/fly.log; echo "-- 임무 노드"; tail -7 $O/mission.log | cut -c1-200
[ $RC = 0 ] || { echo "-- 오류"; tail -4 $O/fake.log; grep -E "ERROR" $O/px4.log | head -5; }
exit $RC
