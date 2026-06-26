#!/usr/bin/env bash
# Zishen 관제(管制) 연동 레이어 기동 — 자율주행 스택 위에 올림.
#   선행: bash /opt/zsrobot/start_nav_system.sh  (라우터/라이다/위치추정/Nav2)
#   이 스크립트: SDK 제어 브리지(로봇 일어섬) + 관제 브리지(UDP 40000) 를 함께 기동.
#
# 관제 Backend 설정: RECEIVER_IP = 이 IPC의 IP, RECEIVER_PORT = 40000
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=89
source /opt/ros/humble/setup.bash
source /opt/zsrobot/zsrobot_ws/install/setup.bash 2>/dev/null
source /opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install/setup.bash 2>/dev/null

PIDS=()
cleanup(){ echo; echo "[관제 브리지 정리]"; for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM

# Nav2 떠 있는지 가벼운 확인
if ! pgrep -f '[b]t_navigator' >/dev/null; then
  echo "⚠️  Nav2(bt_navigator)가 안 보임. 먼저 실행하세요:"
  echo "     bash /opt/zsrobot/start_nav_system.sh"
  echo "   (그래도 진행은 함 — NAV는 Nav2 떠야 동작)"
fi

echo "[1] SDK 제어 브리지 (로봇 일어섬 + odom + STAND/SIT/배터리 훅)"
python3 /opt/zsrobot/cmd_vel_bridge.py /cmd_vel_smoothed >/tmp/cmd_vel_bridge.log 2>&1 & PIDS+=($!)
sleep 8   # standUp(5s) 여유

echo "[2] 관제 브리지 (UDP 40000 ↔ Nav2/cmd_vel/TF)"
python3 /opt/zsrobot/zishen_receiver.py >/tmp/zishen_receiver.log 2>&1 & PIDS+=($!)
sleep 3

IP=$(hostname -I | tr ' ' '\n' | grep -E '^(192|10|172)\.' | head -1)
echo
echo "============================================================"
echo " ✅ Zishen 관제 연동 기동 완료!"
echo "   관제 Backend config →  RECEIVER_IP = ${IP:-<이 IPC IP>}, PORT = 40000"
echo "   검증: python3 /opt/zsrobot/kanje_test_client.py POSITION"
echo "   로그: /tmp/cmd_vel_bridge.log , /tmp/zishen_receiver.log"
echo "   종료: Ctrl+C (로봇 앉음)"
echo "============================================================"
wait
