#!/usr/bin/env bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=89
source /opt/ros/humble/setup.bash
source /opt/zsrobot/zsrobot_ws/install/setup.bash
source /opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install/setup.bash
RVIZ=/opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install/localization/share/localization/rviz/localization_ros2.rviz
exec rviz2 -d "$RVIZ"
