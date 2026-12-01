"""Exercise the ROS core graph under a driven and then paused simulation clock."""

import time

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu

from forestpilot_interfaces.msg import SafetyStatus


def main():
    rclpy.init()
    node = rclpy.create_node("phase1_core_probe")
    clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
    imu = node.create_publisher(Imu, "/forestpilot/input/imu", qos_profile_sensor_data)
    odom = node.create_publisher(Odometry, "/forestpilot/input/odometry", qos_profile_sensor_data)
    state = None
    sim_ns = 1_000_000_000

    def receive(msg):
        nonlocal state
        state = msg

    node.create_subscription(SafetyStatus, "/forestpilot/safety/status", receive, 5)

    def step(invalid_imu=False):
        nonlocal sim_ns
        sim_ns += 20_000_000
        sec, nanosec = divmod(sim_ns, 1_000_000_000)
        stamp = Time(sec=sec, nanosec=nanosec)
        clock.publish(Clock(clock=stamp))
        imu_sample = Imu()
        imu_sample.header.stamp = stamp
        imu_sample.header.frame_id = "imu_link"
        imu_sample.linear_acceleration.z = float("nan") if invalid_imu else 9.81
        imu.publish(imu_sample)
        odom_sample = Odometry(child_frame_id="base_link")
        odom_sample.header.stamp = stamp
        odom_sample.header.frame_id = "odom"
        odom.publish(odom_sample)

    def wait_for(predicate, description, send=None):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if send:
                send()
            rclpy.spin_once(node, timeout_sec=0.05)
            if state is not None and predicate(state):
                return
        raise RuntimeError(f"{description} not observed, last state {state!r}")

    try:
        both_unhealthy = lambda msg: set(msg.unhealthy_inputs) == {"imu", "localization"}
        healthy = lambda msg: msg.inputs_healthy and msg.state == SafetyStatus.NORMAL
        wait_for(both_unhealthy, "startup inhibited")
        wait_for(healthy, "valid IMU and odometry", step)
        wait_for(
            lambda msg: list(msg.unhealthy_inputs) == ["imu"],
            "invalid IMU while localization remains valid", lambda: step(invalid_imu=True),
        )
        wait_for(healthy, "recovery with valid data", step)
        wait_for(both_unhealthy, "input expiry with paused simulation clock")
        print("PASS: live ROS 2 launch, invalid IMU detection and steady-clock expiry")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
