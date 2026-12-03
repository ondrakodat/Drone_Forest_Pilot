"""Launch the ForestPilot monitoring core with a ROS parameter profile."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CORE_NODES = (
    ("forestpilot_sensors", "sensor_monitor"),
    ("forestpilot_localization", "localization_monitor"),
    ("forestpilot_safety", "safety_supervisor"),
)
PERCEPTION_NODES = (
    ("forestpilot_sensors", "camera_processor"),
    ("forestpilot_sensors", "lidar_processor"),
)


def launch_core(context):
    profile = LaunchConfiguration("profile").perform(context)
    namespace = LaunchConfiguration("namespace").perform(context)
    odometry_topic = LaunchConfiguration("odometry_topic").perform(context)
    config_override = LaunchConfiguration("config").perform(context)
    mapping_lidar_frame = LaunchConfiguration("mapping_lidar_frame").perform(context)
    mapping_update_period = LaunchConfiguration("mapping_update_period_sec").perform(context)
    safety_navigation = LaunchConfiguration("safety_navigation").perform(context) == "true"
    exploration = LaunchConfiguration("exploration").perform(context) == "true"
    follow_id = int(LaunchConfiguration("follow_target_id").perform(context))
    if not 0 <= follow_id < 2**63 or (follow_id and exploration):
        raise ValueError("follow_target_id must be nonnegative and follow and exploration are mutually exclusive")
    default_config = Path(get_package_share_directory("forestpilot_bringup")) / "config"
    config = Path(config_override) if config_override else default_config / f"{profile}.yaml"
    if not config.is_file():
        raise FileNotFoundError(f"ROS parameter profile does not exist: {config}")
    nodes = CORE_NODES
    if LaunchConfiguration("perception").perform(context) == "true":
        nodes += PERCEPTION_NODES
    if LaunchConfiguration("mapping").perform(context) == "true":
        nodes += (("forestpilot_mapping", "occupancy_mapper"),)
    if follow_id or LaunchConfiguration("clearance").perform(context) == "true":
        nodes += (("forestpilot_safety", "clearance_server"),)
    if exploration:
        nodes += (("forestpilot_exploration", "frontier_explorer"),)
    if follow_id:
        nodes += (("forestpilot_exploration", "target_follower"),)
    if follow_id or LaunchConfiguration("planning").perform(context) == "true":
        nodes += (("forestpilot_planning", "path_planner"),)

    overrides = {}
    remappings = {"localization_monitor": [("input/odometry", odometry_topic)]}
    if mapping_lidar_frame:
        overrides.setdefault("occupancy_mapper", {})["lidar_frame"] = mapping_lidar_frame
    if mapping_update_period:
        overrides.setdefault("occupancy_mapper", {})["update_period_sec"] = float(mapping_update_period)
    if follow_id:
        overrides["target_follower"] = {"target_id": follow_id}
        overrides["path_planner"] = {"allow_detour": False, "goal_max_age_sec": 0.35}
        remappings["path_planner"] = [("exploration/target", "follow/target")]
    if safety_navigation or follow_id:
        overrides["safety_supervisor"] = {"enforce_navigation": True}

    return [
        LogInfo(msg=f"ForestPilot profile={profile}, namespace={namespace}, odometry={odometry_topic}, parameters={config}"),
        *[
            Node(
                package=package,
                executable=executable,
                name=executable,
                namespace=namespace,
                parameters=[str(config), *([overrides[executable]] if executable in overrides else [])],
                remappings=remappings.get(executable, []),
                output="screen",
            )
            for package, executable in nodes
        ],
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="simulation", choices=["simulation", "hardware"]),
        DeclareLaunchArgument("namespace", default_value="forestpilot"),
        DeclareLaunchArgument("odometry_topic", default_value="input/odometry"),
        DeclareLaunchArgument("perception", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("mapping", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("mapping_lidar_frame", default_value="", description="LiDAR acquisition frame for occupancy mapping"),
        DeclareLaunchArgument("mapping_update_period_sec", default_value="", description="Override the occupancy mapper period"),
        DeclareLaunchArgument("clearance", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("exploration", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("follow_target_id", default_value="0", description="Selected track identity, or zero to disable follow"),
        DeclareLaunchArgument("planning", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("safety_navigation", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("config", default_value="", description="Override the ROS parameter profile"),
        OpaqueFunction(function=launch_core),
    ])
