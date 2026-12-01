"""Run the Phase 1 Gazebo sensor rig and bridge its ground truth into ROS."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    resources = Path(get_package_share_directory("forestpilot_simulation"))
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="forestpilot"),
        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", str(resources / "worlds" / "core.sdf")],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gazebo_bridge",
            namespace=LaunchConfiguration("namespace"),
            parameters=[{"config_file": str(resources / "config" / "core_bridge.yaml")}],
            output="screen",
        ),
    ])
