#!/bin/bash
pattern='ros2 launch|gz sim|arducopter|micro_ros_agent|mavproxy|parameter_bridge|slam_toolbox|robot_state_publisher|topic_tools|lib/uav_mission/'
pkill -INT -f "$pattern"
for _ in $(seq 20); do
    pgrep -f "$pattern" > /dev/null || exit 0
    sleep 0.5
done
pkill -KILL -f "$pattern"
exit 0
