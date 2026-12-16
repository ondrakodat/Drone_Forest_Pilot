#include "trajectory.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "forestpilot_interfaces/msg/safe_response_request.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/vehicle_command_ack.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "px4_msgs/srv/vehicle_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace forestpilot_px4
{
namespace
{
using namespace std::chrono_literals;
using Status = px4_msgs::msg::VehicleStatus;
using Local = px4_msgs::msg::VehicleLocalPosition;
using Land = px4_msgs::msg::VehicleLandDetected;
using Odometry = nav_msgs::msg::Odometry;
using Setpoint = px4_msgs::msg::TrajectorySetpoint;
using Heartbeat = px4_msgs::msg::OffboardControlMode;
using Candidate = forestpilot_interfaces::msg::TrajectoryCandidate;
using Permission = forestpilot_interfaces::msg::NavigationPermission;
using Response = forestpilot_interfaces::msg::SafeResponseRequest;
using Command = px4_msgs::msg::VehicleCommand;
using Ack = px4_msgs::msg::VehicleCommandAck;
using CommandClient = rclcpp::Client<px4_msgs::srv::VehicleCommand>;
using Trigger = std_srvs::srv::Trigger;

constexpr auto kHold = Status::NAVIGATION_STATE_AUTO_LOITER;
constexpr auto kOffboard = Status::NAVIGATION_STATE_OFFBOARD;
constexpr auto kLand = Status::NAVIGATION_STATE_AUTO_LAND;
constexpr auto kPrimeDuration = 1'200'000'000LL;
constexpr auto kFutureTolerance = 50'000'000LL;
constexpr int64_t kOffboardRetryDelay = 500'000'000;

template<typename Clock>
int64_t clock_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    Clock::now().time_since_epoch()).count();
}

int64_t px4_stamp_ns(uint64_t micros)
{
  if (micros > static_cast<uint64_t>(INT64_MAX) / 1000) {
    return -1;
  }
  return static_cast<int64_t>(micros * 1000);
}

std::string topic_version(const std::string & topic, uint32_t version)
{
  return version == 0 ? topic : topic + "_v" + std::to_string(version);
}

template<typename Message>
struct Latest
{
  typename Message::ConstSharedPtr message;
  int64_t stamp{};
  int64_t received{};

  void store(typename Message::ConstSharedPtr value, int64_t stamp_ns)
  {
    message = std::move(value);
    stamp = stamp_ns;
    received = clock_ns<std::chrono::steady_clock>();
  }

  const Message * fresh(int64_t now, int64_t steady, int64_t age) const
  {
    if (!message || stamp <= 0 || steady - received >= age ||
      now - stamp >= age || now - stamp < -kFutureTolerance)
    {
      return nullptr;
    }
    return message.get();
  }
};

struct ModeCommand
{
  uint8_t mode;
  uint64_t identity;
  uint32_t code;
  CommandClient::FutureAndRequestId future;
  int64_t deadline;
  int64_t retry_at;
  std::optional<CommandClient::FutureAndRequestId> retry{};
  bool acknowledged{false};
};

struct Session
{
  uint64_t identity;
  int64_t started;
  int64_t started_steady;
  Alignment alignment;
};

class SitlOffboard final : public rclcpp::Node
{
public:
  SitlOffboard()
  : Node("px4_sitl_offboard")
  {
    const auto * enable = std::getenv("FORESTPILOT_SITL_OFFBOARD");
    bool sim_time = false;
    if (!enable || std::string_view(enable) != "1" ||
      !get_parameter("use_sim_time", sim_time) || !sim_time)
    {
      throw std::invalid_argument("the Offboard adapter requires the isolated SITL profile and simulation time");
    }

    frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_ = declare_parameter<std::string>("base_frame", "base_link");
    if (frame_ == base_ || frame_.empty() || base_.empty() || frame_[0] == '/' || base_[0] == '/') {
      throw std::invalid_argument("odom_frame and base_frame must be distinct and nonempty");
    }
    system_ = device_id("target_system");
    component_ = device_id("target_component");
    min_height_ = positive("min_height_m", 1.0);
    max_error_ = positive("max_setpoint_error_m", 0.6);
    alignment_error_ = positive("max_alignment_error_m", 0.5);
    heading_error_ = positive("max_heading_error_rad", 0.35);
    status_age_ = duration("status_timeout_sec", 5.0);
    local_age_ = duration("position_timeout_sec", 0.4);
    land_age_ = duration("land_detector_timeout_sec", 8.0);
    lease_age_ = duration("lease_timeout_sec", 0.25);
    response_age_ = duration("response_receipt_timeout_sec", 0.35);
    clock_age_ = duration("clock_timeout_sec", 0.35);
    command_age_ = duration("command_timeout_sec", 4.0);
    prime_timeout_ = duration("prime_timeout_sec", 8.0);
    allow_handoff_ = declare_parameter<bool>("allow_handoff", false);
    allow_map_revalidation_ = declare_parameter<bool>("allow_map_revalidation", false);
    trace_inhibition_ = declare_parameter<bool>("trace_inhibition", false);
    velocity_feedforward_ = declare_parameter<bool>("velocity_feedforward", false);
    acceleration_feedforward_ = declare_parameter<bool>("acceleration_feedforward", false);
    world_enu_ = declare_parameter<bool>("world_enu", false);

    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "vehicle/offboard/diagnostics", 10);
    heartbeat_ = create_publisher<Heartbeat>("/fmu/in/offboard_control_mode", rclcpp::SensorDataQoS());
    setpoints_ = create_publisher<Setpoint>("/fmu/in/trajectory_setpoint", rclcpp::SensorDataQoS());
    commands_ = create_client<px4_msgs::srv::VehicleCommand>("/fmu/vehicle_command");

    const auto status_topic = declare_parameter<std::string>(
      "status_topic", topic_version("/fmu/out/vehicle_status", Status::MESSAGE_VERSION));
    const auto position_topic = declare_parameter<std::string>(
      "position_topic", topic_version("/fmu/out/vehicle_local_position", Local::MESSAGE_VERSION));
    watch_px4(status_, status_topic);
    watch_px4(local_, position_topic);
    // VehicleLandDetected is unversioned on the pinned PX4 DDS interface.
    watch_px4(land_, "/fmu/out/vehicle_land_detected");
    subscriptions_.push_back(create_subscription<Odometry>(
      "localization/odometry", rclcpp::SensorDataQoS(),
      [this](const Odometry::ConstSharedPtr message) {
        const auto stamp = stamp_ns(message->header.stamp);
        if (stamp > odometry_.stamp) {
          odometry_.store(message, stamp);
        }
      }));
    subscriptions_.push_back(create_subscription<Candidate>(
      "planning/candidate", rclcpp::QoS(1).transient_local(),
      [this](const Candidate::ConstSharedPtr message) {receive_candidate(message);}));
    if (allow_handoff_) {
      subscriptions_.push_back(create_subscription<Candidate>(
        "planning/successor", rclcpp::QoS(1),
        [this](const Candidate::ConstSharedPtr message) {receive_successor(message);}));
    }
    subscriptions_.push_back(create_subscription<Permission>(
      "safety/navigation_permission", 5,
      [this](const Permission::ConstSharedPtr message) {receive_permission(message);}));
    subscriptions_.push_back(create_subscription<Response>(
      "safety/safe_response", 5,
      [this](const Response::ConstSharedPtr message) {receive_response(message);}));
    start_service_ = create_service<Trigger>(
      "vehicle/start_offboard",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {start(*reply);});

    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_backward.nanoseconds = -1;
    // Only the flag crosses the ROS time-source thread. All control state belongs to this executor.
    clock_jump_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t &) {epoch_changed_.store(true);}, threshold);
    timer_ = create_wall_timer(50ms, [this]() {update();});
  }

private:
  uint8_t device_id(const char * name)
  {
    const auto value = declare_parameter<int64_t>(name, 1);
    if (value < 1 || value > 255) {
      throw std::invalid_argument(std::string(name) + " must be between 1 and 255");
    }
    return static_cast<uint8_t>(value);
  }

  double positive(const char * name, double default_value)
  {
    const auto value = declare_parameter<double>(name, default_value);
    if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument(std::string(name) + " must be finite and positive");
    }
    return value;
  }

  int64_t duration(const char * name, double default_value)
  {
    const auto seconds = positive(name, default_value);
    if (seconds >= static_cast<double>(INT64_MAX / kNsPerSecond / 2)) {
      throw std::invalid_argument(std::string(name) + " is outside the supported time range");
    }
    return std::max<int64_t>(1, std::llround(seconds * kNsPerSecond));
  }

  template<typename Message>
  void watch_px4(Latest<Message> & storage, const std::string & topic)
  {
    subscriptions_.push_back(create_subscription<Message>(
      topic, rclcpp::SensorDataQoS(),
      [&storage](const typename Message::ConstSharedPtr message) {
        const auto stamp = px4_stamp_ns(message->timestamp);
        if (stamp > storage.stamp) {
          storage.store(message, stamp);
        }
      }));
  }

  void receive_candidate(Candidate::ConstSharedPtr message)
  {
    const auto id = message->trajectory_id;
    if (!id) {
      trajectory_.count = 0;
      candidate_.reset();
      if (owns_mode_) {
        abort("planner withdrew the active trajectory", now().nanoseconds());
      } else {
        map_permission_ = {};
        permission_.pending = {};
        clear_successor();
      }
    } else if (id > latest_candidate_) {
      latest_candidate_ = id;
      map_permission_ = {};
      permission_.pending = {};
      clear_successor();
      candidate_ = trajectory_.load(*message, frame_) ? std::move(message) : nullptr;
    } else if (candidate_ && id == candidate_->trajectory_id && *candidate_ != *message) {
      trajectory_.count = 0;
      candidate_.reset();
      permission_.pending = {};
      clear_successor();
      if (owns_mode_) {
        abort("trajectory content changed under the same identity", now().nanoseconds());
      }
    }
  }

  void receive_successor(Candidate::ConstSharedPtr message)
  {
    if (!owns_mode_ || !session_ || !candidate_) {
      return;
    }
    const auto id = message->trajectory_id;
    if (id == 0) {
      clear_successor();
    } else if (id > latest_candidate_) {
      latest_candidate_ = id;
      successor_ = successor_trajectory_.load(*message, frame_) ? std::move(message) : nullptr;
    } else if (successor_ && id == successor_->trajectory_id && *successor_ != *message) {
      clear_successor();
    }
  }

  void receive_permission(Permission::ConstSharedPtr message)
  {
    const auto stamp = stamp_ns(message->header.stamp);
    const auto tick = now().nanoseconds();
    const auto steady = clock_ns<std::chrono::steady_clock>();
    permission_.activate(trajectory_, tick);
    if (allow_map_revalidation_ && message->granted && candidate_ &&
      message->trajectory_id == trajectory_.id && message->map_revision != trajectory_.revision)
    {
      if (message->map_revision > trajectory_.revision && stamp > permission_.current.stamp &&
        (!map_permission_.message || stamp > map_permission_.stamp))
      {
        map_permission_ = {std::move(message), stamp, steady};
        const auto * status = flight_status(tick, steady);
        if (!epoch_changed_.load() && tick >= last_ros_ && steady - clock_advanced_ < clock_age_ &&
          armed(status) && !status->failsafe && map_binding_mode(*status))
        {
          try_map_rebind(tick, steady);
        }
      }
      return;
    }
    if (allow_handoff_ && owns_mode_ && message->granted && candidate_ &&
      message->trajectory_id > candidate_->trajectory_id)
    {
      if ((!successor_permission_.message || stamp > successor_permission_.stamp) &&
        (!permission_.current.message || stamp >= permission_.current.stamp))
      {
        successor_permission_ = {std::move(message), stamp, steady};
      }
      return;
    }
    if (allow_handoff_ && message->granted && candidate_ &&
      message->trajectory_id < candidate_->trajectory_id)
    {
      return;
    }
    const bool revoked = !message->granted;
    if (permission_.receive({std::move(message), stamp, steady}, trajectory_, frame_,
      tick, lease_age_, kFutureTolerance) && revoked && owns_mode_)
    {
      abort("supervisor denied navigation permission", tick);
    }
  }

  void clear_successor()
  {
    successor_.reset();
    successor_trajectory_.count = 0;
    successor_permission_ = {};
  }

  bool map_binding_mode(const Status & status) const
  {
    // PX4 can report Offboard before its command reply arrives. Only the binding may advance.
    return status.nav_state == kHold ||
           (session_ && owns_mode_ && status.nav_state == kOffboard &&
           (!pending_ || (pending_->mode == kOffboard && pending_->identity == session_->identity)));
  }

  void try_map_rebind(int64_t tick, int64_t steady)
  {
    if (!map_permission_.message || steady - map_permission_.received >= lease_age_ ||
      map_permission_.stamp <= permission_.current.stamp || !authorized(tick, steady) ||
      !trajectory_.rebind(*map_permission_.message, frame_, tick, lease_age_))
    {
      return;
    }
    if (successor_ && successor_trajectory_.revision != trajectory_.revision) {
      clear_successor();
    }
    permission_.bind(std::move(map_permission_));
    map_permission_ = {};
    report("map_revalidated", "accepted a renewed lease for the same trajectory", tick,
      trajectory_.revision, kOffboard);
  }

  void try_handoff(int64_t tick, int64_t steady)
  {
    if (!successor_ || !successor_permission_.message || !authorized(tick, steady) ||
      !successor_trajectory_.allows(*successor_permission_.message, frame_, tick,
        steady - successor_permission_.received, lease_age_) ||
      !trajectory_.continuous_with(successor_trajectory_, tick, session_->alignment))
    {
      return;
    }
    trajectory_ = successor_trajectory_;
    candidate_ = std::move(successor_);
    permission_.bind(std::move(successor_permission_));
    clear_successor();
    report("handoff", "accepted continuous trajectory successor", tick, trajectory_.id, kOffboard);
  }

  void receive_response(Response::ConstSharedPtr message)
  {
    const auto id = message->request_id;
    if (id == 0) {
      response_ = {};
    } else if (id > latest_request_ &&
      (message->response == Response::HOLD || message->response == Response::LAND))
    {
      latest_request_ = id;
      const auto stamp = stamp_ns(message->header.stamp);
      response_.store(std::move(message), stamp);
    } else if (id == latest_request_ && response_.message && *response_.message != *message) {
      response_ = {};
    }
  }

  bool authorized(int64_t tick, int64_t steady) const
  {
    const auto & lease = permission_.current;
    return lease.message && trajectory_.allows(*lease.message, frame_, tick, steady - lease.received, lease_age_);
  }

  const Status * flight_status(int64_t tick, int64_t steady) const
  {
    const auto * status = status_.fresh(tick, steady, status_age_);
    return status && status->system_id == system_ && status->component_id == component_ ?
           status : nullptr;
  }

  static bool armed(const Status * status)
  {
    return status && status->arming_state == Status::ARMING_STATE_ARMED;
  }

  const char * position_error(
    int64_t tick, int64_t steady, const Odometry *& odometry, const Local *& local) const
  {
    odometry = odometry_.fresh(tick, steady, local_age_);
    local = local_.fresh(tick, steady, local_age_);
    if (!local || !odometry || odometry->header.frame_id != frame_ || odometry->child_frame_id != base_) {
      return "fresh aligned odometry and PX4 local position are required";
    }
    if (!local->xy_valid || !local->z_valid || !local->v_xy_valid || !local->v_z_valid ||
      !local->heading_good_for_control || !std::isfinite(local->heading) ||
      !finite({local->x, local->y, local->z}) || !finite({local->vx, local->vy, local->vz}) ||
      !finite(ned_vector(odometry->pose.pose.position)) ||
      !finite(ned_vector(odometry->twist.twist.linear)))
    {
      return "PX4 or ROS localization is invalid";
    }
    const auto * land = land_.fresh(tick, steady, land_age_);
    if (!land) {
      return "PX4 land detector report is missing or stale";
    }
    if (land->landed || land->ground_contact || -local->z < min_height_) {
      return "vehicle must already be airborne above the SITL minimum height";
    }
    return nullptr;
  }

  void start(Trigger::Response & reply)
  {
    const auto tick = now().nanoseconds();
    const auto steady = clock_ns<std::chrono::steady_clock>();
    permission_.activate(trajectory_, tick);
    const auto * status = flight_status(tick, steady);
    if (epoch_changed_.load() || clock_advanced_ == 0 || steady - clock_advanced_ >= clock_age_) {
      reply.message = "simulation clock is not advancing";
    } else if (session_ || pending_ || owns_mode_) {
      reply.message = "an Offboard operation is already in progress";
    } else if (!armed(status) || status->nav_state != kHold || status->failsafe || !status->takeoff_time) {
      reply.message = "PX4 must be armed and airborne in Hold without failsafe";
    } else if (!authorized(tick, steady)) {
      reply.message = "no fresh permission matches a trajectory";
    } else if (!commands_->service_is_ready()) {
      reply.message = "PX4 command service is unavailable";
    } else {
      const Odometry * odometry;
      const Local * local;
      if (const auto * error = position_error(tick, steady, odometry, local)) {
        reply.message = error;
        return;
      }
      const auto alignment = Alignment::establish(*odometry, *local, world_enu_);
      if (!alignment) {
        reply.message = "wait for a stationary Hold before establishing frame alignment";
        return;
      }
      last_session_ = std::max(last_session_ + 1, static_cast<uint64_t>(clock_ns<std::chrono::system_clock>()));
      session_ = Session{last_session_, tick, steady, *alignment};
      reply.success = true;
      reply.message = "priming Offboard request " + std::to_string(last_session_);
      report("priming", reply.message, tick, last_session_, kOffboard);
    }
  }

  void report(
    const char * outcome, const std::string & detail, int64_t tick, uint64_t id, uint8_t mode,
    bool warning = false, const PermissionReceipt * unbound_map_permission = nullptr)
  {
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = rclcpp::Time(tick, RCL_ROS_TIME);
    auto & status = message.status.emplace_back();
    status.level = warning ? status.WARN : status.OK;
    status.name = get_fully_qualified_name();
    status.message = detail;
    status.values.resize(3);
    status.values[0].set__key("outcome").set__value(outcome);
    status.values[1].set__key("request_id").set__value(std::to_string(id));
    status.values[2].set__key("requested_mode").set__value(std::to_string(mode));
    if (unbound_map_permission) {
      add_inhibition_trace(status, tick, *unbound_map_permission);
    }
    diagnostics_->publish(message);
    if (warning) {
      RCLCPP_WARN(get_logger(), "%s", detail.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", detail.c_str());
    }
  }

  void add_inhibition_trace(
    diagnostic_msgs::msg::DiagnosticStatus & status, int64_t tick,
    const PermissionReceipt & unbound_map_permission) const
  {
    const auto add = [&status](const std::string & key, auto value) {
        status.values.emplace_back().set__key(key).set__value(std::to_string(value));
      };
    const auto add_permission = [&status, &add](
        const std::string & prefix, const PermissionReceipt & permission) {
        add(prefix + "_present", static_cast<bool>(permission.message));
        if (permission.message) {
          add(prefix + "_trajectory_id", permission.message->trajectory_id);
          add(prefix + "_map_revision", permission.message->map_revision);
          add(prefix + "_granted", permission.message->granted);
          add(prefix + "_issued_ros_ns", permission.stamp);
          add(prefix + "_expires_ros_ns", stamp_ns(permission.message->expires_at));
          add(prefix + "_received_steady_ns", permission.received);
          status.values.emplace_back().set__key(prefix + "_detail").set__value(permission.message->detail);
        }
      };
    add("steady_now_ns", clock_ns<std::chrono::steady_clock>());
    add("trajectory_id", trajectory_.id);
    add("map_revision", trajectory_.revision);
    add("candidate_present", static_cast<bool>(candidate_));
    add("trajectory_contains_ros_now", trajectory_.includes(tick));
    add("lease_timeout_ns", lease_age_);
    add_permission("permission", permission_.current);
    add_permission("early_permission", permission_.pending);
    add_permission("pending_permission", unbound_map_permission);
  }

  void cancel_command()
  {
    if (pending_) {
      commands_->remove_pending_request(pending_->future.request_id);
      if (pending_->retry) {
        commands_->remove_pending_request(pending_->retry->request_id);
      }
      pending_.reset();
    }
  }

  void abort(const char * detail, int64_t tick)
  {
    clear_successor();
    auto unbound_map_permission = std::move(map_permission_);
    map_permission_ = {};
    if (session_) {
      report("inhibited", detail, tick, session_->identity, kOffboard, true,
        trace_inhibition_ ? &unbound_map_permission : nullptr);
      session_.reset();
    }
    permission_.pending = {};
    if (pending_ && pending_->mode == kOffboard) {
      cancel_command();
    }
  }

  px4_msgs::srv::VehicleCommand::Request::SharedPtr mode_request(uint8_t mode, int64_t tick) const
  {
    auto request = std::make_shared<px4_msgs::srv::VehicleCommand::Request>();
    auto & command = request->request;
    command.timestamp = static_cast<uint64_t>(tick / 1000);
    command.target_system = command.source_system = system_;
    command.target_component = command.source_component = component_;
    command.from_external = true;
    if (mode == kLand) {
      command.command = Command::VEHICLE_CMD_NAV_LAND;
      command.param4 = command.param5 = command.param6 = std::numeric_limits<float>::quiet_NaN();
      command.param7 = std::numeric_limits<double>::quiet_NaN();
    } else {
      command.command = Command::VEHICLE_CMD_DO_SET_MODE;
      // PX4 custom main mode AUTO or OFFBOARD, with AUTO's LOITER submode.
      command.param1 = 1.0f;
      command.param2 = mode == kHold ? 4.0f : 6.0f;
      command.param3 = mode == kHold ? 3.0f : 0.0f;
    }
    return request;
  }

  bool send(uint8_t mode, uint64_t id, int64_t tick, int64_t steady, int64_t deadline)
  {
    if (epoch_changed_.load() || !commands_->service_is_ready() || steady >= deadline) {
      return false;
    }
    const auto request = mode_request(mode, tick);
    cancel_command();
    const auto retry_at = mode == kOffboard ?
      steady + std::min((deadline - steady) / 2, kOffboardRetryDelay) : deadline;
    try {
      pending_.emplace(ModeCommand{
        mode, id, request->request.command, commands_->async_send_request(request), deadline,
        retry_at});
    } catch (const rclcpp::exceptions::RCLError &) {
      report("rejected", "PX4 command service could not send the request", tick, id, mode, true);
      return false;
    }
    report("sent", "PX4 mode command sent", tick, id, mode);
    return true;
  }

  void poll_command(const Status * status, int64_t tick, int64_t steady)
  {
    if (!pending_) {
      return;
    }
    const auto id = pending_->identity;
    const auto mode = pending_->mode;
    if (steady >= pending_->deadline) {
      const auto * missing = pending_->acknowledged ? "telemetry confirmation" : "service acknowledgement";
      report("timeout", std::string("PX4 mode command timed out waiting for ") + missing, tick, id, mode, true);
      cancel_command();
      if (mode == kOffboard) {
        session_.reset();
      }
      return;
    }
    CommandClient::FutureAndRequestId * reply = nullptr;
    if (!pending_->acknowledged) {
      if (pending_->future.wait_for(0ns) == std::future_status::ready) {
        reply = &pending_->future;
      } else if (pending_->retry && pending_->retry->wait_for(0ns) == std::future_status::ready) {
        reply = &*pending_->retry;
      }
    }
    if (reply) {
      const auto response = reply->get();
      if (!response || response->reply.command != pending_->code ||
        response->reply.result != Ack::VEHICLE_CMD_RESULT_ACCEPTED)
      {
        const auto result = response ? std::to_string(response->reply.result) : std::string("unavailable");
        report("rejected", "PX4 rejected mode command (result " + result + ")", tick, id, mode, true);
        cancel_command();
        if (mode == kOffboard) {
          session_.reset();
          if (status && status->nav_state == kHold) {
            owns_mode_ = false;
          }
        }
        return;
      }
      pending_->acknowledged = true;
      report("acknowledged", "PX4 acknowledged mode command", tick, id, mode);
    }
    if (pending_->acknowledged && status && status->nav_state == mode) {
      report("confirmed", "PX4 telemetry confirmed the requested mode", tick, id, mode);
      cancel_command();
    } else if (!pending_->acknowledged && mode == kOffboard && steady >= pending_->retry_at &&
      session_ && session_->identity == id && owns_mode_ && armed(status) && !status->failsafe &&
      status->nav_state == kOffboard && authorized(tick, steady) && commands_->service_is_ready())
    {
      // Reconfirm the mode PX4 already reports, preserving the original deadline and reply.
      pending_->retry_at = pending_->deadline;
      try {
        pending_->retry.emplace(commands_->async_send_request(mode_request(mode, tick)));
        report("retried", "PX4 Offboard command retried while awaiting acknowledgement", tick, id, mode);
      } catch (const rclcpp::exceptions::RCLError &) {
        report("retry_failed", "PX4 command service could not retry the Offboard request", tick, id, mode, true);
      }
    }
  }

  bool safe_response(int64_t tick, int64_t steady)
  {
    const auto * request = response_.message.get();
    if (!request || request->request_id <= sent_request_ || request->header.frame_id != frame_ ||
      response_.stamp <= 0 || response_.stamp > tick || steady - response_.received >= response_age_)
    {
      return false;
    }
    const auto end = stamp_ns(request->expires_at);
    if (end <= tick) {
      return false;
    }
    abort("safety requested an exit from Offboard", tick);
    const auto mode = request->response == Response::HOLD ? kHold : kLand;
    const auto deadline = steady + std::min(end - tick, command_age_);
    if (send(mode, request->request_id, tick, steady, deadline)) {
      sent_request_ = request->request_id;
    }
    return true;
  }

  void reset_epoch(int64_t tick)
  {
    abort("simulation clock reset", tick);
    cancel_command();
    status_ = {};
    local_ = {};
    land_ = {};
    odometry_ = {};
    permission_ = {};
    response_ = {};
    candidate_.reset();
    trajectory_.count = 0;
    last_output_ = clock_advanced_ = 0;
  }

  const char * update_session(const Status & status, int64_t tick, int64_t steady)
  {
    if ((status.nav_state != kHold && status.nav_state != kOffboard) ||
      (status.nav_state == kOffboard && !owns_mode_))
    {
      return "operator or PX4 selected a different flight mode";
    }
    if (allow_map_revalidation_ && map_binding_mode(status)) {
      try_map_rebind(tick, steady);
    }
    const bool allowed = authorized(tick, steady);
    if (owns_mode_ && !allowed) {
      return "matching navigation permission was lost or expired";
    }
    const Odometry * odometry;
    const Local * local;
    if (const auto * error = position_error(tick, steady, odometry, local)) {
      return error;
    }
    if (!session_->alignment.consistent(*odometry, *local, alignment_error_, heading_error_)) {
      return "PX4 local frame reset or alignment changed";
    }
    if (allow_handoff_ && owns_mode_ && status.nav_state == kOffboard && !pending_) {
      try_handoff(tick, steady);
    }
    if (!owns_mode_ && steady - session_->started_steady > prime_timeout_) {
      return "Offboard priming deadline expired";
    }
    if (owns_mode_ && !pending_ && status.nav_state != kOffboard) {
      return "PX4 exited Offboard";
    }
    const auto micros = static_cast<uint64_t>(tick / 1000);
    if (micros <= last_output_ || epoch_changed_.load()) {
      return nullptr;
    }
    if (status.nav_state == kOffboard && !pending_) {
      Setpoint setpoint;
      if (!trajectory_.sample(tick, session_->alignment, setpoint, nullptr,
        velocity_feedforward_, acceleration_feedforward_))
      {
        return "trajectory execution window has ended or has not started";
      }
      if (distance({setpoint.position[0], setpoint.position[1], setpoint.position[2]},
        {local->x, local->y, local->z}) > max_error_)
      {
        return "setpoint is beyond the permitted tracking error";
      }
      setpoints_->publish(setpoint);
    }
    Heartbeat heartbeat;
    heartbeat.timestamp = micros;
    heartbeat.position = true;
    heartbeat_->publish(heartbeat);
    last_output_ = micros;
    if (!owns_mode_ && allowed && tick - session_->started >= kPrimeDuration) {
      owns_mode_ = send(kOffboard, session_->identity, tick, steady, steady + command_age_);
    }
    return nullptr;
  }

  void update()
  {
    const auto tick = now().nanoseconds();
    const auto steady = clock_ns<std::chrono::steady_clock>();
    if (epoch_changed_.exchange(false) || tick < last_ros_) {
      reset_epoch(tick);
    }
    if (tick > last_ros_) {
      clock_advanced_ = steady;
    }
    last_ros_ = tick;
    if (tick <= 0 || steady - clock_advanced_ >= clock_age_) {
      abort("simulation clock stopped", tick);
      return;
    }
    permission_.activate(trajectory_, tick);
    const auto * status = flight_status(tick, steady);
    poll_command(status, tick, steady);
    if (!armed(status) || status->failsafe) {
      abort("PX4 status is unavailable, disarmed or in failsafe", tick);
      if (status && status->nav_state != kOffboard) {
        owns_mode_ = false;
      }
    } else if (owns_mode_ && status->nav_state == kOffboard && safe_response(tick, steady)) {
      return;
    } else if (session_) {
      if (const auto * error = update_session(*status, tick, steady)) {
        abort(error, tick);
      }
    } else if (status->nav_state != kOffboard && !pending_) {
      owns_mode_ = false;
      if (allow_map_revalidation_ && status->nav_state == kHold) {
        try_map_rebind(tick, steady);
      }
    }
  }

  std::string frame_, base_;
  uint8_t system_{}, component_{};
  double min_height_{}, max_error_{}, alignment_error_{}, heading_error_{};
  int64_t status_age_{}, local_age_{}, land_age_{}, lease_age_{}, response_age_{}, clock_age_{},
    command_age_{}, prime_timeout_{};
  Latest<Status> status_;
  Latest<Local> local_;
  Latest<Land> land_;
  Latest<Odometry> odometry_;
  BoundPermission permission_;
  PermissionReceipt map_permission_;
  Latest<Response> response_;
  Candidate::ConstSharedPtr candidate_;
  Trajectory trajectory_;
  Candidate::ConstSharedPtr successor_;
  Trajectory successor_trajectory_;
  PermissionReceipt successor_permission_;
  std::optional<Session> session_;
  std::optional<ModeCommand> pending_;
  uint64_t latest_candidate_{}, latest_request_{}, sent_request_{}, last_session_{}, last_output_{};
  int64_t last_ros_{}, clock_advanced_{};
  bool owns_mode_{false};
  bool allow_handoff_{false};
  bool allow_map_revalidation_{false};
  bool trace_inhibition_{false};
  bool velocity_feedforward_{false};
  bool acceleration_feedforward_{false};
  bool world_enu_{false};
  std::atomic<bool> epoch_changed_{false};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_;
  rclcpp::Publisher<Setpoint>::SharedPtr setpoints_;
  CommandClient::SharedPtr commands_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Service<Trigger>::SharedPtr start_service_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace
}  // namespace forestpilot_px4

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<forestpilot_px4::SitlOffboard>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("px4_sitl_offboard"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
