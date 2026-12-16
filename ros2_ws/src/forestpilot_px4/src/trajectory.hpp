#ifndef FORESTPILOT_PX4__TRAJECTORY_HPP_
#define FORESTPILOT_PX4__TRAJECTORY_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "forestpilot_interfaces/msg/navigation_permission.hpp"
#include "forestpilot_interfaces/msg/trajectory_candidate.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"

namespace forestpilot_px4
{

constexpr int64_t kNsPerSecond = 1'000'000'000;
constexpr std::size_t kMaxSamples = 512;
using Vector = std::array<double, 3>;

template<typename Stamp>
int64_t stamp_ns(const Stamp & stamp)
{
  if (stamp.nanosec >= kNsPerSecond) {
    return -1;
  }
  return static_cast<int64_t>(stamp.sec) * kNsPerSecond + stamp.nanosec;
}

template<typename Coordinates>
Vector ned_vector(const Coordinates & value)
{
  return {value.y, value.x, -value.z};
}

bool finite(const Vector & vector);
double distance(const Vector & a, const Vector & b);

struct Alignment
{
  double heading;
  Vector translation;
  std::array<uint8_t, 3> reset_counters;

  static std::optional<Alignment> establish(
    const nav_msgs::msg::Odometry & odometry, const px4_msgs::msg::VehicleLocalPosition & local,
    bool world_enu = false);
  Vector transform(const Vector & position) const;
  bool consistent(
    const nav_msgs::msg::Odometry & odometry, const px4_msgs::msg::VehicleLocalPosition & local,
    double position_tolerance, double heading_tolerance) const;
};

struct Trajectory
{
  struct Sample
  {
    int64_t offset{};
    Vector position{};
    Vector linear_velocity{};
    Vector linear_acceleration{};
    double yaw{};
  };

  uint64_t id{};
  uint64_t revision{};
  int64_t start{};
  int64_t expiry{};
  std::size_t count{};
  std::array<Sample, kMaxSamples> samples{};

  // Cache only the fields needed by the fixed-period setpoint loop.
  bool load(
    const forestpilot_interfaces::msg::TrajectoryCandidate & message, std::string_view frame);
  bool includes(int64_t now) const;
  bool allows(
    const forestpilot_interfaces::msg::NavigationPermission & lease, std::string_view frame,
    int64_t now, int64_t receipt_age, int64_t max_age) const;
  bool rebind(
    const forestpilot_interfaces::msg::NavigationPermission & lease, std::string_view frame,
    int64_t now, int64_t max_age);
  bool sample(
    int64_t now, const Alignment & alignment, px4_msgs::msg::TrajectorySetpoint & output,
    Vector * velocity = nullptr, bool velocity_feedforward = false,
    bool acceleration_feedforward = false) const;
  bool continuous_with(const Trajectory & next, int64_t now, const Alignment & alignment) const;

private:
  bool lease_is_live(
    const forestpilot_interfaces::msg::NavigationPermission & lease, std::string_view frame,
    int64_t now, int64_t receipt_age, int64_t max_age) const;
};

struct PermissionReceipt
{
  forestpilot_interfaces::msg::NavigationPermission::ConstSharedPtr message;
  int64_t stamp{};
  int64_t received{};
};

struct BoundPermission
{
  PermissionReceipt current;
  PermissionReceipt pending;

  bool receive(
    PermissionReceipt incoming, const Trajectory & trajectory, std::string_view frame,
    int64_t now, int64_t max_age, int64_t early_window);
  void activate(const Trajectory & trajectory, int64_t now);
  void bind(PermissionReceipt receipt);
};

}  // namespace forestpilot_px4

#endif  // FORESTPILOT_PX4__TRAJECTORY_HPP_
