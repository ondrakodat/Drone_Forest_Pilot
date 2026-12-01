"""Check consistency, validity and TF for live or substituted odometry."""

import argparse
from math import hypot, isclose
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import InputStatus


class Probe:
    def __init__(self, node, namespace, source_topic):
        self.node = node
        self.health = None
        self.samples = {name: {} for name in ("source", "pose", "odometry", "tf")}
        self.store_transform = self.recorder("tf")
        for kind, topic, name in (
            (Odometry, source_topic, "source"),
            (PoseWithCovarianceStamped, f"{namespace}/localization/pose", "pose"),
            (Odometry, f"{namespace}/localization/odometry", "odometry"),
        ):
            node.create_subscription(kind, topic, self.recorder(name), qos_profile_sensor_data)
        node.create_subscription(TFMessage, "/tf", self.record_transforms, qos_profile_sensor_data)
        node.create_subscription(InputStatus, f"{namespace}/health/localization", self.record_health, 5)

    def recorder(self, name):
        def record(msg):
            samples = self.samples[name]
            samples[stamp_ns(msg.header.stamp)] = msg
            if len(samples) > 40:
                samples.pop(next(iter(samples)))

        return record

    def record_health(self, message):
        self.health = message

    def record_transforms(self, message):
        for transform in message.transforms:
            if (transform.header.frame_id, transform.child_frame_id) == ("odom", "base_link"):
                self.store_transform(transform)

    def wait(self, check, description, send=None):
        deadline = time.monotonic() + 30
        next_send = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if send is not None and now >= next_send:
                send()
                next_send = now + 0.02
            rclpy.spin_once(self.node, timeout_sec=0.01 if send is not None else 0.25)
            result = check()
            if result:
                return result
        counts = {name: len(samples) for name, samples in self.samples.items()}
        raise RuntimeError(f"{description}; observed {counts}, health: {self.health!r}")

    def has_state(self, state):
        return self.health is not None and self.health.state == state

    def matching_stamp(self):
        if not self.has_state(InputStatus.VALID):
            return None
        stamp = stamp_ns(self.health.last_valid_stamp)
        if stamp <= 0 or not all(stamp in samples for samples in self.samples.values()):
            return None
        source, pose, odometry, tf = (self.samples[name][stamp] for name in ("source", "pose", "odometry", "tf"))
        assert pose.header == odometry.header == tf.header == source.header
        assert odometry.child_frame_id == tf.child_frame_id == source.child_frame_id == "base_link"
        assert pose.pose == odometry.pose
        assert tuple(pose.pose.covariance) == tuple(source.pose.covariance)
        assert odometry.twist == source.twist
        position = pose.pose.pose.position
        assert position == source.pose.pose.position
        assert (position.x, position.y, position.z) == (
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z,
        )
        orientation = pose.pose.pose.orientation
        assert orientation == tf.transform.rotation
        assert isclose(hypot(orientation.x, orientation.y, orientation.z, orientation.w), 1.0, abs_tol=1e-12)
        return stamp


def check_live(probe):
    buffer = Buffer()
    listener = TransformListener(buffer, probe.node)

    def connected_at_pose_time():
        stamp = probe.matching_stamp()
        if stamp is None:
            return False
        try:
            for frame in ("imu_link", "lidar_link", "oakd_optical_frame"):
                buffer.lookup_transform("odom", frame, Time(nanoseconds=stamp))
        except TransformException:
            return False
        return True

    try:
        probe.wait(connected_at_pose_time, "no consistent Gazebo pose and sensor TF at the accepted acquisition stamp")
        print("PASS: live Gazebo odometry, pose, orientation, validity and sensor TF share the acquisition stamp")
    finally:
        listener.unregister()


def check_replacement(probe, source_topic):
    clock = probe.node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
    provider = probe.node.create_publisher(Odometry, source_topic, qos_profile_sensor_data)
    sim_ns = 8 * SECOND_NS
    rejected = set()

    def send(child="base_link"):
        nonlocal sim_ns
        sim_ns += 20_000_000
        stamp = Time(nanoseconds=sim_ns).to_msg()
        clock.publish(Clock(clock=stamp))
        odometry = Odometry(child_frame_id=child)
        odometry.header.stamp = stamp
        odometry.header.frame_id = "odom"
        odometry.pose.pose.position.x = 1.25
        odometry.pose.pose.position.y = -0.75
        odometry.pose.pose.position.z = 0.4
        odometry.pose.pose.orientation.z = 0.711
        odometry.pose.pose.orientation.w = 0.711
        odometry.pose.covariance[0] = 0.04
        if child != "base_link":
            rejected.add(sim_ns)
        provider.publish(odometry)

    probe.wait(lambda: probe.has_state(InputStatus.MISSING), "missing localization at startup")
    valid_stamp = probe.wait(probe.matching_stamp, "alternate odometry source did not reach pose and TF", send)
    rotation = probe.samples["pose"][valid_stamp].pose.pose.orientation
    assert isclose(rotation.z, 2 ** -0.5) and isclose(rotation.w, 2 ** -0.5)
    probe.wait(
        lambda: probe.has_state(InputStatus.INVALID) and "expected odometry" in probe.health.detail,
        "bad child frame was not rejected", lambda: send(child="other_body"),
    )
    probe.wait(probe.matching_stamp, "no recovery after invalid odometry", send)
    assert all(not rejected.intersection(probe.samples[name]) for name in ("pose", "odometry", "tf"))
    check_stale(probe)
    sim_ns = SECOND_NS
    probe.wait(probe.matching_stamp, "no recovery with a new simulation clock epoch", send)
    assert stamp_ns(probe.health.last_valid_stamp) < valid_stamp
    print("PASS: remapped provider, preserved pose and normalized rotation, rejected frames, and clock-reset recovery")


def check_stale(probe):
    probe.wait(
        lambda: probe.has_state(InputStatus.STALE) and stamp_ns(probe.health.last_valid_stamp) > 0,
        "previously valid localization did not expire while the clock was paused",
    )
    print("PASS: localization expired on the steady clock while the ROS clock was paused")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("expected", choices=["live", "stale", "replacement"])
    parser.add_argument("--namespace", default="forestpilot")
    parser.add_argument("--source", default="input/odometry")
    args = parser.parse_args()
    namespace = args.namespace.strip("/")
    namespace = f"/{namespace}" if namespace else ""
    source = args.source if args.source.startswith("/") else f"{namespace}/{args.source}"
    rclpy.init()
    node = rclpy.create_node("localization_probe")
    try:
        probe = Probe(node, namespace, source)
        if args.expected == "live":
            check_live(probe)
        elif args.expected == "stale":
            check_stale(probe)
        else:
            check_replacement(probe, source)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
