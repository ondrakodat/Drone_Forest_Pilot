"""Measure mapper and planner output while a warehouse sensor bag plays."""

import json
from collections import Counter
from time import monotonic_ns

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import ExplorationTarget, MissionStatus, NavigationPermission, TrajectoryCandidate


def timing(samples):
    if not samples:
        return None
    median, p95 = np.percentile(samples, (50, 95))
    return {"samples": len(samples), "median": round(float(median), 2), "p95": round(float(p95), 2)}


def measure(node):
    first_clock = clock = None
    first_wall = last_wall = None
    altitude = 0.0
    diagnostics = {}
    candidates = {}
    goals = set()
    grants = set()
    mission_reports = Counter()
    started = None

    def observe_clock(message):
        nonlocal first_clock, clock, first_wall, last_wall
        current = stamp_ns(message.clock)
        if clock is not None and current <= clock:
            return
        clock, last_wall = current, monotonic_ns()
        if first_clock is None:
            first_clock, first_wall = clock, last_wall

    def observe_altitude(message):
        nonlocal altitude
        altitude = message.pose.pose.position.z

    def observe_map(message):
        if not message.status or clock is None:
            return
        values = {item.key: item.value for item in message.status[0].values}
        fused = int(values["depth_clouds"]) > 0 and int(values["lidar_clouds"]) > 0
        diagnostics[int(values["revision"])] = (
            monotonic_ns(), (clock - stamp_ns(message.header.stamp)) / 1e6,
            float(values["ray_update_ms"]), fused,
        )

    def observe_candidate(message):
        if message.trajectory_id and message.points:
            candidates.setdefault(message.map_revision, monotonic_ns())

    def observe_goal(message):
        if message.target_id:
            goals.add(message.map_revision)

    def observe_permission(message):
        if message.granted:
            grants.add(message.map_revision)

    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Clock, "/clock", observe_clock, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/forestpilot/input/odometry", observe_altitude, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, "/forestpilot/mapping/diagnostics", observe_map, 5)
    node.create_subscription(ExplorationTarget, "/forestpilot/exploration/target", observe_goal, retained)
    node.create_subscription(MissionStatus, "/forestpilot/exploration/status",
                             lambda msg: mission_reports.update([msg.detail.split(" (")[0]]), retained)
    node.create_subscription(TrajectoryCandidate, "/forestpilot/planning/candidate", observe_candidate, retained)
    node.create_subscription(NavigationPermission, "/forestpilot/safety/navigation_permission", observe_permission, 5)
    begin = node.create_client(Trigger, "/forestpilot/exploration/start")

    deadline = monotonic_ns() + 180 * SECOND_NS
    while monotonic_ns() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if started is None and altitude >= 2.3 and diagnostics and begin.service_is_ready():
            started = begin.call_async(Trigger.Request())
        if last_wall is not None and monotonic_ns() - last_wall > 2 * SECOND_NS:
            break
    if first_wall is None or last_wall <= first_wall:
        raise RuntimeError("replay did not advance the ROS clock")

    matched = candidates.keys() & diagnostics.keys()
    waits = [(candidates[revision] - diagnostics[revision][0]) / 1e6 for revision in matched
             if candidates[revision] >= diagnostics[revision][0]]
    print(json.dumps({
        "clock_to_wall_ratio": round((clock - first_clock) / (last_wall - first_wall), 3),
        "sim_seconds": round((clock - first_clock) / SECOND_NS, 3),
        "map_updates": len(diagnostics),
        "fused_updates": sum(entry[3] for entry in diagnostics.values()),
        "map_acquisition_age_ms": timing([entry[1] for entry in diagnostics.values() if entry[1] >= 0]),
        "ray_update_ms": timing([entry[2] for entry in diagnostics.values()]),
        "goal_revisions": len(goals),
        "exploration_reports": dict(mission_reports),
        "candidate_revisions": len(candidates),
        "matched_candidate_revisions": len(matched),
        "granted_revisions": len(grants),
        "map_diagnostic_to_candidate_ms": timing(waits),
    }), flush=True)
    if started is None or not started.done() or not started.result().success:
        raise RuntimeError("replay did not start exploration at hover altitude")
    if not any(entry[3] for entry in diagnostics.values()) or not matched:
        raise RuntimeError("replay needs fused map updates and a candidate matched to a generated map revision")


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("sensor_replay_probe")
    try:
        measure(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
