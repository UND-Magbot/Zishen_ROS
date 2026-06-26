#!/usr/bin/env bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=89
source /opt/ros/humble/setup.bash
source /opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install/setup.bash
echo "맵 재발행 (rviz가 받게)..."
ros2 service call /load_map_service robots_dog_msgs/srv/LoadMap "{pcd_path: '$HOME/.jszr/map/map.pcd'}" 2>/dev/null | grep -i message
