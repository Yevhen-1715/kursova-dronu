#!/bin/bash
cd "$(dirname "$0")/../ros2_ws/src/uav_mission" || exit 1
python3 -m pytest -q -p no:cacheprovider \
    --cov=uav_mission.core --cov-branch --cov-report=term "$@"
