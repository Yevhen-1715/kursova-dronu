from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("uav_mission"))
    bringup = Path(get_package_share_directory("ardupilot_gz_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("x", default_value="9.0"),
        DeclareLaunchArgument("y", default_value="1.5"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(bringup / "launch" / "iris_maze.launch.py")
            ),
            launch_arguments={
                "rviz": "false",
                "use_gz_sim_gui": LaunchConfiguration("gui"),
                "lidar_dim": "2",
                "x": LaunchConfiguration("x"),
                "y": LaunchConfiguration("y"),
            }.items(),
        ),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[str(share / "config" / "slam.yaml")],
            output="log",
        ),
    ])
