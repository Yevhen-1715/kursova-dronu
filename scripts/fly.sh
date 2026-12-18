#!/bin/bash
name="${1:?Вкажіть назву запуску}"
shift
root="$(cd "$(dirname "$0")/.." && pwd)"
output="$root/results/$name"

source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
source "$root/ros2_ws/install/setup.bash"

"$root/scripts/stop.sh"
rm -rf "$output"
mkdir -p "$output"
work="$(mktemp -d)"
cd "$work" || exit 1

ros2 launch uav_mission simulation.launch.py gui:="${GUI:-false}" \
    > "$output/simulation.log" 2>&1 &
trap '"$root/scripts/stop.sh"' EXIT

ros2 launch uav_mission mission.launch.py output:="$output" "$@" 2>&1 \
    | tee "$output/mission.log"

grep -q '"result": "FINISHED"' "$output/summary.json" 2>/dev/null
