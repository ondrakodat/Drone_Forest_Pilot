"""Verify a selected moving track through the real follow, planner and safety nodes."""

from itertools import product
from time import monotonic, time_ns

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Header

from forestpilot_interfaces.msg import ExplorationTarget, InputStatus, NavigationPermission, OccupancyGrid3D
from forestpilot_interfaces.msg import OccupancyVoxel, TrackedTarget, TrajectoryCandidate, VehicleState

PREFIX = "/forestpilot/"


def check(node):
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tracks = node.create_publisher(TrackedTarget, PREFIX + "follow/track", 1)
    maps = node.create_publisher(OccupancyGrid3D, PREFIX + "mapping/occupancy", retained)
    poses = node.create_publisher(Odometry, PREFIX + "input/odometry", qos_profile_sensor_data)
    imus = node.create_publisher(Imu, PREFIX + "input/imu", qos_profile_sensor_data)
    depth_health = node.create_publisher(InputStatus, PREFIX + "health/depth", 5)
    vehicles = node.create_publisher(VehicleState, PREFIX + "vehicle/state", 5)
    received = {}
    for kind, key, topic, qos in (
        (ExplorationTarget, "goal", "follow/target", retained),
        (TrajectoryCandidate, "candidate", "planning/candidate", retained),
        (NavigationPermission, "permission", "safety/navigation_permission", 5),
        (DiagnosticArray, "diagnostic", "follow/diagnostics", retained),
    ):
        node.create_subscription(kind, PREFIX + topic, lambda msg, tag=key: received.update({tag: msg}), qos)

    track_id = 42
    target = (8.5, 3.5, 0.0)
    valid = True
    blocked = False
    next_map = 0.0
    size = (12, 9, 6)
    clear = [OccupancyVoxel(index=index, state=OccupancyVoxel.FREE)
             for index in product(*(range(width) for width in size))]
    obstructed = [voxel if tuple(voxel.index) != (4, 3, 2)
                  else OccupancyVoxel(index=(4, 3, 2), state=OccupancyVoxel.OCCUPIED) for voxel in clear]

    def send():
        nonlocal next_map
        stamp = node.get_clock().now().to_msg()
        header = Header(frame_id="odom", stamp=stamp)
        pose = Odometry(header=header, child_frame_id="base_link")
        pose.pose.pose.position = Point(x=2.5, y=3.5, z=2.5)
        poses.publish(pose)
        imu = Imu(header=Header(frame_id="imu_link", stamp=stamp))
        imu.linear_acceleration.z = 9.81
        imus.publish(imu)
        depth_health.publish(InputStatus(header=header, input_name="depth", state=InputStatus.VALID,
                                         last_valid_stamp=stamp))
        vehicles.publish(VehicleState(header=header, connected=True, armed=True, mode=VehicleState.MODE_HOLD))
        if monotonic() >= next_map:
            maps.publish(OccupancyGrid3D(header=header, revision=time_ns(), resolution=1.0, size=size,
                                         voxels=obstructed if blocked else clear))
            next_map = monotonic() + 0.6
        if target is not None:
            tracks.publish(TrackedTarget(header=header, target_id=track_id, valid=valid, position=Point(
                x=target[0], y=target[1], z=target[2],
            )))

    def wait_for(predicate, description, timeout=7.0):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            send()
            cycle = monotonic() + 0.05
            while monotonic() < cycle:
                rclpy.spin_once(node, timeout_sec=0.01)
                if predicate():
                    return True
        if description:
            raise RuntimeError(f"{description}. Last permission: {received.get('permission')}")
        return False

    def active():
        return "goal" in received and received["goal"].target_id != 0

    def leased():
        return (active() and received.get("candidate") is not None and received.get("permission") is not None
                and received["candidate"].trajectory_id != 0 and received["permission"].granted
                and received["candidate"].trajectory_id == received["permission"].trajectory_id)

    def withdrawn():
        return ("goal" in received and not active() and "candidate" in received and "permission" in received
                and received["candidate"].trajectory_id == 0 and not received["permission"].granted)

    def diagnostic(level, detail):
        if "diagnostic" not in received:
            return False
        status = received["diagnostic"].status[0]
        return status.level == level and detail in status.message

    assert not wait_for(active, None, timeout=1.2)
    track_id = 7
    wait_for(leased, "selected track did not reach independent clearance and permission")
    wait_for(lambda: diagnostic(DiagnosticStatus.OK, "approach goal is ready"), "ready diagnostic was not published")
    pose = received["goal"].goal.pose
    assert (pose.position.x, pose.position.y, pose.position.z) == (3.5, 3.5, 2.5)
    target = (8.5, 5.5, 0.0)
    wait_for(lambda: active() and received["goal"].goal.pose.position.y > 3.6, "goal did not follow lateral motion")
    print("PASS: only the selected track drove bounded approach goals through the planner and safety guard")

    valid = False
    wait_for(withdrawn, "invalid track did not withdraw the goal and permission")
    valid = True
    target = (8.5, 3.5, 0.0)
    wait_for(leased, "follow did not resume on a fresh track")
    target = None
    wait_for(withdrawn, "track expiry did not withdraw the goal and permission", timeout=1.5)
    wait_for(lambda: diagnostic(DiagnosticStatus.WARN, "selected track is stale"), "track expiry diagnostic was absent")
    print("PASS: invalid and expired tracks withdrew the goal, timed candidate and permission")

    blocked = True
    next_map = 0.0
    target = (8.5, 3.5, 0.0)
    assert not wait_for(active, None, timeout=1.2)
    wait_for(lambda: diagnostic(DiagnosticStatus.WARN, "intersects occupied voxel"), "occupied diagnostic was absent")
    blocked = False
    next_map = 0.0
    wait_for(leased, "follow did not resume with live track and clear map")
    target = (5.0, 3.5, 0.0)
    wait_for(withdrawn, "target inside stand-off did not withdraw permission")
    wait_for(lambda: diagnostic(DiagnosticStatus.OK, "within stand-off"), "stand-off diagnostic was absent")
    print("PASS: an occupied approach and a target inside stand-off withheld motion goals")
    print("PASS: follow diagnostics identify ready, stale, obstructed and stand-off conditions")


def main():
    rclpy.init()
    node = rclpy.create_node("follow_probe")
    try:
        check(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
