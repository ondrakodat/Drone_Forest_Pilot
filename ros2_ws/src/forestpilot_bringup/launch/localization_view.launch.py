"""Open RViz with the ForestPilot pose and transform displays."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_directory = Path(get_package_share_directory("forestpilot_bringup")) / "config"
    display = PathJoinSubstitution([str(config_directory), [LaunchConfiguration("view"), ".rviz"]])
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="forestpilot"),
        DeclareLaunchArgument("fixed_frame", default_value="odom"),
        DeclareLaunchArgument("view", default_value="localization", choices=["localization", "mapping"]),
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        Node(
            package="rviz2",
            executable="rviz2",
            name="localization_view",
            namespace=LaunchConfiguration("namespace"),
            arguments=["-d", display, "-f", LaunchConfiguration("fixed_frame")],
            parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
            output="screen",
        ),
    ])
