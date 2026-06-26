#!/usr/bin/env bash
# zsRobot 자율주행 전체 시스템 기동 (라우터→라이다→위치추정→스캔변환→Nav2)
# 로봇 제어는 별도: python3 /opt/zsrobot/cmd_vel_bridge.py /cmd_vel_smoothed
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=89
source /opt/ros/humble/setup.bash
source /opt/zsrobot/zsrobot_ws/install/setup.bash
source /opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install/setup.bash
WS=/opt/zsrobot/zsrobot_ws
MAP_PCD="$HOME/.jszr/map/map.pcd"
MAP_YAML="$HOME/.jszr/map/map.yaml"
PARAMS=/opt/zsrobot/navigo_params_real.yaml
PIDS=()
cleanup(){ echo;echo "[전체 정리]"; for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done; pkill -f '[l]ivox_ros_driver2_node' 2>/dev/null; pkill -f '[r]mw_zenohd' 2>/dev/null; exit 0; }
trap cleanup INT TERM

echo "[1] Zenoh 라우터"; pkill -f '[r]mw_zenohd' 2>/dev/null; sleep 1
ros2 run rmw_zenoh_cpp rmw_zenohd >/tmp/zenohd.log 2>&1 & PIDS+=($!); sleep 3

echo "[2] 라이다 → /livox/lidar (PointCloud2)"
ros2 launch $WS/lidar_pc2.launch.py >/tmp/lidar_loc.log 2>&1 & PIDS+=($!); sleep 6

echo "[3] localization (node + static TF base_link->livox_frame)"
ros2 launch localization localization.launch.py >/tmp/localization.log 2>&1 & PIDS+=($!); sleep 7

echo "[4] 맵 로드 + 위치추정 활성화"
ros2 service call /load_map_service robots_dog_msgs/srv/LoadMap "{pcd_path: '$MAP_PCD'}" 2>/dev/null | grep -i message | sed 's/^/    /'
sleep 2
ros2 service call /localization_state/service robots_dog_msgs/srv/LocalizationState "{data: 2}" 2>/dev/null | grep -i "message" | sed 's/^/    /'
sleep 3

echo "[4b] map→odom TF relay (표준 odom 트리: localization + SDK odom)"
python3 /opt/zsrobot/map_to_odom.py >/tmp/map_to_odom.log 2>&1 & PIDS+=($!); sleep 2

echo "[5] 3D→2D 스캔 변환 (/laser_scan)"
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/livox/lidar -r scan:=/laser_scan \
  -p target_frame:=base_link -p min_height:=-0.3 -p max_height:=1.5 \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 -p angle_increment:=0.0087 \
  -p range_min:=0.3 -p range_max:=30.0 -p use_sim_time:=false -p scan_time:=0.1 \
  >/tmp/p2l.log 2>&1 & PIDS+=($!); sleep 3

echo "[6] Nav2 스택 (map_server·costmap·planner·controller·bt_navigator)"
ros2 launch robot_navigo navigation_launch.py \
  use_sim_time:=false autostart:=true map:="$MAP_YAML" params_file:="$PARAMS" \
  >/tmp/nav2.log 2>&1 & PIDS+=($!); sleep 12

echo
echo "============================================================"
echo " ✅ 자율주행 시스템 기동 완료!"
echo "   로봇 제어 연결(별도 터미널): python3 /opt/zsrobot/cmd_vel_bridge.py /cmd_vel_smoothed"
echo "   rviz:  bash /opt/zsrobot/rviz_nav.sh   → Nav2 Goal 클릭"
echo "   종료:  Ctrl+C"
echo "============================================================"
wait
