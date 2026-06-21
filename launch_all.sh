#!/bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export WEBOTS_HOME=/usr/local/webots
export USER=root
ros2 launch lidar_robot robot_launch.py
