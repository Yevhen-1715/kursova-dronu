#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
cd "$(dirname "$0")/../ros2_ws"
colcon build --packages-select uav_mission
