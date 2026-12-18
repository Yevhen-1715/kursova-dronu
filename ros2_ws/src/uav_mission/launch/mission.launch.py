import json
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, Shutdown, TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from uav_mission.core.route import load_route
from uav_mission.core.settings import OVERRIDABLE, merge_settings


def create_nodes(context):
    config = Path(get_package_share_directory("uav_mission")) / "config"

    def argument(name):
        return LaunchConfiguration(name).perform(context)

    route_file = str(config / "routes" / f"{argument('route')}.yaml")
    scenario_file = str(config / "scenarios" / f"{argument('scenario')}.yaml")
    with (config / "mission.yaml").open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    settings = merge_settings(
        document, {name: argument(name) for name in OVERRIDABLE}
    )
    run_info = {
        "scenario": argument("scenario"),
        "route": load_route(route_file).offsets,
        **{name: settings[node][name] for name, node in OVERRIDABLE.items()},
    }
    settings["mission_manager"]["route_file"] = route_file
    settings["obstacle_spawner"] = {"scenario_file": scenario_file}
    settings["flight_logger"] = {
        "output_dir": argument("output"),
        "run_info": json.dumps(run_info),
    }
    on_exit = {
        "flight_logger": Shutdown(),
        "mission_manager": TimerAction(period=30.0, actions=[Shutdown()]),
    }
    return [
        Node(
            package="uav_mission",
            executable=name,
            name=name,
            output="screen",
            parameters=[parameters],
            on_exit=on_exit.get(name),
        )
        for name, parameters in settings.items()
    ]


def generate_launch_description():
    defaults = {
        "route": "r10",
        "scenario": "none",
        "output": "/course/results/last",
        **dict.fromkeys(OVERRIDABLE, ""),
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        OpaqueFunction(function=create_nodes),
    ])
