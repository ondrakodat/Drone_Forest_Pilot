"""Execute authorized trajectory samples using the isolated Gazebo/PX4 SITL transport."""

import os
from dataclasses import dataclass
from math import dist, isfinite
from time import time_ns

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from px4_msgs.srv import VehicleCommand as CommandService
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_srvs.srv import Trigger

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import NavigationPermission, SafeResponseRequest, TrajectoryCandidate
from forestpilot_planning.candidate import validate_candidate
from forestpilot_px4.command import Alignment, Receipt, fresh_lease, timed_position, versioned
from forestpilot_px4.setpoint import ned_vector
from forestpilot_px4.telemetry import STATUS_TOPIC

HOLD = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
LAND = VehicleStatus.NAVIGATION_STATE_AUTO_LAND


@dataclass
class ModeCommand:
    mode: int
    identity: int
    code: int
    future: object
    deadline: int
    acknowledged: bool = False


class SitlOffboard(Node):
    def __init__(self):
        super().__init__("px4_sitl_offboard")
        if os.environ.get("FORESTPILOT_SITL_OFFBOARD") != "1" or not self.get_parameter("use_sim_time").value:
            raise ValueError("the Offboard adapter requires the isolated SITL profile and simulation time")
        self.frame = self.declare_parameter("odom_frame", "odom").value
        self.base = self.declare_parameter("base_frame", "base_link").value
        if self.frame == self.base or any(not frame or frame.startswith("/") for frame in (self.frame, self.base)):
            raise ValueError("odom_frame and base_frame must be distinct and nonempty")
        self.system = self.declare_parameter("target_system", 1).value
        self.component = self.declare_parameter("target_component", 1).value
        if not all(0 < value <= 255 for value in (self.system, self.component)):
            raise ValueError("PX4 system and component identifiers must be between 1 and 255")
        self.min_height = self.positive("min_height_m", 1.0)
        self.max_jump = self.positive("max_setpoint_error_m", 0.6)
        self.alignment_error = self.positive("max_alignment_error_m", 0.5)
        self.heading_error = self.positive("max_heading_error_rad", 0.35)
        self.status_age = self.duration("status_timeout_sec", 5.0)
        self.local_age = self.duration("position_timeout_sec", 0.4)
        self.land_age = self.duration("land_detector_timeout_sec", 8.0)
        self.lease_age = self.duration("lease_timeout_sec", 0.25)
        self.response_age = self.duration("response_receipt_timeout_sec", 0.35)
        self.clock_age = self.duration("clock_timeout_sec", 0.35)
        self.command_age = self.duration("command_timeout_sec", 4.0)
        self.prime_time = 1_200_000_000
        self.prime_timeout = self.duration("prime_timeout_sec", 8.0)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.samples = {}
        self.candidate = None
        self.offsets = ()
        self.latest_candidate = self.latest_request = self.sent_request = 0
        self.alignment = None
        self.session = None
        self.owns_mode = False
        self.pending = None
        self.last_ros = self.clock_advanced = self.last_output_us = 0
        self.last_epoch_changed = False
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.on_clock_reset,
        )
        self.diagnostics = self.create_publisher(DiagnosticArray, "vehicle/offboard/diagnostics", 10)
        self.heartbeat = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", qos_profile_sensor_data)
        self.setpoints = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos_profile_sensor_data)
        self.commands = self.create_client(CommandService, "/fmu/vehicle_command")
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        status_topic = self.declare_parameter("status_topic", STATUS_TOPIC).value
        position_topic = self.declare_parameter(
            "position_topic", versioned("/fmu/out/vehicle_local_position", VehicleLocalPosition),
        ).value
        self.create_subscription(VehicleStatus, status_topic, self.receiver("status"), qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, position_topic, self.receiver("local"), qos_profile_sensor_data)
        land_topic = versioned("/fmu/out/vehicle_land_detected", VehicleLandDetected)
        self.create_subscription(VehicleLandDetected, land_topic, self.receiver("land"), qos_profile_sensor_data)
        self.create_subscription(Odometry, "localization/odometry", self.receiver("odom"), qos_profile_sensor_data)
        self.create_subscription(TrajectoryCandidate, "planning/candidate", self.receive_candidate, retained)
        self.create_subscription(NavigationPermission, "safety/navigation_permission", self.receive_permission, 5)
        self.create_subscription(SafeResponseRequest, "safety/safe_response", self.receive_response, 5)
        self.create_service(Trigger, "vehicle/start_offboard", self.start)
        self.create_timer(0.05, self.update, clock=self.steady)

    def positive(self, name, default):
        value = self.declare_parameter(name, default).value
        if not isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def duration(self, name, default):
        return max(1, round(seconds_parameter(self, name, default) * SECOND_NS))

    def store(self, name, msg):
        self.samples[name] = Receipt(msg, self.steady.now().nanoseconds)

    def receiver(self, name):
        def receive(msg):
            previous = self.samples.get(name)
            if name == "odom":
                stamp = stamp_ns(msg.header.stamp)
                prior = stamp_ns(previous.value.header.stamp) if previous is not None else 0
            else:
                stamp = msg.timestamp
                prior = previous.value.timestamp if previous is not None else 0
            if stamp > prior:
                self.store(name, msg)

        return receive

    def receive_candidate(self, msg):
        identity = msg.trajectory_id
        if not identity:
            self.candidate, self.offsets = None, ()
            return
        if identity <= self.latest_candidate:
            if identity == self.latest_candidate and self.candidate is not None and msg != self.candidate:
                self.candidate, self.offsets = None, ()
            return
        self.latest_candidate = identity
        self.candidate, self.offsets = None, ()
        if len(msg.points) <= 512 and not validate_candidate(msg, self.frame, msg.map_revision, 0):
            self.candidate = msg
            self.offsets = tuple(stamp_ns(point.time_from_start) for point in msg.points)

    def receive_permission(self, msg):
        previous = self.samples.get("permission")
        if previous is not None:
            stamp = stamp_ns(msg.header.stamp)
            last_stamp = stamp_ns(previous.value.header.stamp)
            if stamp < last_stamp or (stamp == last_stamp and msg.granted):
                return
        self.store("permission", msg)

    def receive_response(self, msg):
        if not msg.request_id:
            self.samples.pop("response", None)
            return
        if msg.request_id > self.latest_request and msg.response in (SafeResponseRequest.HOLD, SafeResponseRequest.LAND):
            self.latest_request = msg.request_id
            self.store("response", msg)
        elif msg.request_id == self.latest_request:
            previous = self.samples.get("response")
            if previous is not None and msg != previous.value:
                self.samples.pop("response", None)

    def on_clock_reset(self, _):
        self.last_epoch_changed = True

    def fresh(self, name, now, steady_now, age):
        sample = self.samples.get(name)
        if sample is None or steady_now - sample.at >= age:
            return None
        value = sample.value
        stamp = stamp_ns(value.header.stamp) if name == "odom" else value.timestamp * 1000
        if not (0 < stamp and -50_000_000 <= now - stamp < age):
            return None
        return value

    def ready_position(self, now, steady_now):
        local = self.fresh("local", now, steady_now, self.local_age)
        land = self.fresh("land", now, steady_now, self.land_age)
        odom = self.fresh("odom", now, steady_now, self.local_age)
        if (local is None or odom is None or odom.header.frame_id != self.frame or odom.child_frame_id != self.base):
            raise ValueError("fresh aligned odometry and PX4 local position are required")
        if (not (local.xy_valid and local.z_valid and local.v_xy_valid and local.v_z_valid and local.heading_good_for_control)
                or not all(isfinite(value) for value in (local.x, local.y, local.z, local.vx, local.vy, local.vz, local.heading))
                or not all(isfinite(value) for value in ned_vector(odom.pose.pose.position) + ned_vector(odom.twist.twist.linear))):
            raise ValueError("PX4 or ROS localization is invalid")
        if land is None:
            raise ValueError("PX4 land detector report is missing or stale")
        if land.landed or land.ground_contact or -local.z < self.min_height:
            raise ValueError("vehicle must already be airborne above the SITL minimum height")
        return odom, local

    def report(self, outcome, detail, now, identity=0, mode=0, *, warning=False):
        status = DiagnosticStatus(
            name=self.get_fully_qualified_name(), message=detail,
            level=DiagnosticStatus.WARN if warning else DiagnosticStatus.OK,
            values=[KeyValue(key="outcome", value=outcome), KeyValue(key="request_id", value=str(identity)),
                    KeyValue(key="requested_mode", value=str(mode))],
        )
        info = DiagnosticArray(status=[status])
        info.header.stamp = now.to_msg()
        self.diagnostics.publish(info)
        if warning:
            self.get_logger().warning(detail)
        else:
            self.get_logger().info(detail)

    def authority(self, now, steady_now):
        return fresh_lease(self.samples.get("permission"), self.candidate, now, steady_now, self.lease_age)

    def flight_status(self, now, steady_now):
        status = self.fresh("status", now, steady_now, self.status_age)
        if status is not None and status.system_id == self.system and status.component_id == self.component:
            return status
        return None

    @staticmethod
    def armed(status):
        return status is not None and status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def start(self, _, response):
        now = self.get_clock().now()
        steady_now = self.steady.now().nanoseconds
        status = self.flight_status(now.nanoseconds, steady_now)
        try:
            if self.last_epoch_changed or not self.clock_advanced or steady_now - self.clock_advanced >= self.clock_age:
                raise ValueError("simulation clock is not advancing")
            if self.session is not None or self.pending is not None or self.owns_mode:
                raise ValueError("an Offboard operation is already in progress")
            if not self.armed(status) or status.nav_state != HOLD or status.failsafe or not status.takeoff_time:
                raise ValueError("PX4 must be armed and airborne in Hold without failsafe")
            if not self.authority(now.nanoseconds, steady_now):
                raise ValueError("no fresh permission matches a trajectory")
            if not self.commands.service_is_ready():
                raise ValueError("PX4 command service is unavailable")
            odometry, local = self.ready_position(now.nanoseconds, steady_now)
            self.alignment = Alignment.establish(odometry, local)
        except ValueError as error:
            response.message = str(error)
            return response
        self.session = (time_ns(), now.nanoseconds, steady_now)
        response.success = True
        response.message = f"priming Offboard request {self.session[0]}"
        self.report("priming", response.message, now, self.session[0], OFFBOARD)
        return response

    def cancel_command(self):
        if self.pending is not None:
            future = self.pending.future
            self.commands.remove_pending_request(future)
            future.cancel()
            self.pending = None

    def send(self, mode, identity, now, steady_now, deadline):
        if not self.commands.service_is_ready() or steady_now >= deadline:
            return False
        fields = {}
        if mode == LAND:
            code = VehicleCommand.VEHICLE_CMD_NAV_LAND
            fields = {"param4": float("nan"), "param5": float("nan"), "param6": float("nan"), "param7": float("nan")}
        else:
            code = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            # PX4 custom main mode AUTO or OFFBOARD, with AUTO's LOITER submode.
            fields = {"param1": 1.0, "param2": 4.0 if mode == HOLD else 6.0,
                      "param3": 3.0 if mode == HOLD else 0.0}
        command = VehicleCommand(
            command=code, target_system=self.system, target_component=self.component, source_system=self.system,
            source_component=self.component, from_external=True, timestamp=now.nanoseconds // 1000, **fields,
        )
        self.cancel_command()
        future = self.commands.call_async(CommandService.Request(request=command))
        self.pending = ModeCommand(mode, identity, code, future, deadline)
        self.report("sent", "PX4 mode command sent", now, identity, mode)
        return True

    def poll_command(self, status, now, steady_now):
        pending = self.pending
        if pending is None:
            return
        if steady_now >= pending.deadline:
            missing = "telemetry confirmation" if pending.acknowledged else "service acknowledgement"
            self.report("timeout", f"PX4 mode command timed out waiting for {missing}", now,
                        pending.identity, pending.mode, warning=True)
            self.cancel_command()
            if pending.mode == OFFBOARD:
                self.session = None
            return
        if not pending.acknowledged and pending.future.done():
            future = pending.future
            reply = None if future.cancelled() or future.exception() is not None else future.result().reply
            if reply is None or reply.command != pending.code or reply.result != VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
                result = reply.result if reply is not None else "unavailable"
                self.report("rejected", f"PX4 rejected mode command (result {result})",
                            now, pending.identity, pending.mode, warning=True)
                self.cancel_command()
                if pending.mode == OFFBOARD:
                    self.session = None
                    if status is not None and status.nav_state == HOLD:
                        self.owns_mode = False
                return
            pending.acknowledged = True
            self.report("acknowledged", "PX4 acknowledged mode command", now, pending.identity, pending.mode)
        if pending.acknowledged and status is not None and status.nav_state == pending.mode:
            self.report("confirmed", "PX4 telemetry confirmed the requested mode", now, pending.identity, pending.mode)
            self.pending = None

    def safe_response(self, now, steady_now):
        item = self.samples.get("response")
        if item is None or item.value.request_id <= self.sent_request:
            return False
        message = item.value
        start, end = stamp_ns(message.header.stamp), stamp_ns(message.expires_at)
        if (message.header.frame_id != self.frame
                or not (0 < start <= now.nanoseconds < end and 0 <= steady_now - item.at < self.response_age)):
            return False
        self.abort("safety requested an exit from Offboard", now)
        mode = HOLD if message.response == SafeResponseRequest.HOLD else LAND
        deadline = steady_now + min(end - now.nanoseconds, self.command_age)
        if self.send(mode, message.request_id, now, steady_now, deadline):
            self.sent_request = message.request_id
        return True

    def abort(self, detail, now):
        if self.session is not None:
            self.report("inhibited", detail, now, self.session[0], OFFBOARD, warning=True)
            self.session = None
            self.alignment = None
        if self.pending is not None and self.pending.mode == OFFBOARD:
            self.cancel_command()

    def reset_epoch(self, now):
        self.abort("simulation clock reset", now)
        self.cancel_command()
        self.samples.clear()
        self.candidate, self.offsets = None, ()
        self.last_output_us = self.clock_advanced = 0
        self.last_epoch_changed = False

    def update(self):
        now = self.get_clock().now()
        steady_now = self.steady.now().nanoseconds
        tick = now.nanoseconds
        if self.last_epoch_changed or tick < self.last_ros:
            self.reset_epoch(now)
        if tick > self.last_ros:
            self.clock_advanced = steady_now
        self.last_ros = tick
        if tick <= 0 or steady_now - self.clock_advanced >= self.clock_age:
            self.abort("simulation clock stopped", now)
            return
        status = self.flight_status(tick, steady_now)
        self.poll_command(status, now, steady_now)
        if not self.armed(status) or status.failsafe:
            self.abort("PX4 status is unavailable, disarmed or in failsafe", now)
            if status is not None and status.nav_state != OFFBOARD:
                self.owns_mode = False
            return
        if self.owns_mode and status.nav_state == OFFBOARD and self.safe_response(now, steady_now):
            return
        if self.session is None:
            if status.nav_state != OFFBOARD and self.pending is None:
                self.owns_mode = False
            return
        identity, started, started_steady = self.session
        try:
            if status.nav_state not in (HOLD, OFFBOARD) or (status.nav_state == OFFBOARD and not self.owns_mode):
                raise ValueError("operator or PX4 selected a different flight mode")
            authorized = self.authority(tick, steady_now)
            if self.owns_mode and not authorized:
                raise ValueError("matching navigation permission was lost or expired")
            odometry, local = self.ready_position(tick, steady_now)
            if not self.alignment.consistent(odometry, local, self.alignment_error, self.heading_error):
                raise ValueError("PX4 local frame reset or alignment changed")
            if not self.owns_mode and steady_now - started_steady > self.prime_timeout:
                raise ValueError("Offboard priming deadline expired")
            # Once Offboard was confirmed, a return to Hold needs a new explicit start.
            if self.owns_mode and self.pending is None and status.nav_state != OFFBOARD:
                raise ValueError("PX4 exited Offboard")
            timestamp_us = tick // 1000
            if timestamp_us <= self.last_output_us:
                return
            if status.nav_state == OFFBOARD and self.pending is None:
                setpoint = timed_position(self.candidate, self.offsets, tick, self.alignment, timestamp_us)
                if dist(setpoint.position, (local.x, local.y, local.z)) > self.max_jump:
                    raise ValueError("setpoint is beyond the permitted tracking error")
                self.setpoints.publish(setpoint)
            self.heartbeat.publish(OffboardControlMode(timestamp=timestamp_us, position=True))
            self.last_output_us = timestamp_us
            if not self.owns_mode and authorized and tick - started >= self.prime_time:
                self.owns_mode = self.send(OFFBOARD, identity, now, steady_now, steady_now + self.command_age)
        except ValueError as error:
            self.abort(str(error), now)


def main(args=None):
    run_node(SitlOffboard, args)
