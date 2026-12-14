#!/bin/bash
cd "$(dirname "$(realpath "$0")")"
./QGroundControl.AppImage &
distrobox enter ros2-humble -- bash -c '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/ros2_ws/install/ardupilot_gazebo/share
export QT_QPA_PLATFORM=xcb
cd $(mktemp -d)
ros2 launch ardupilot_gz_bringup iris_maze.launch.py lidar_dim:=2 rviz:=false'
