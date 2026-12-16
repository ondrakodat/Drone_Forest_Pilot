#include "trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace forestpilot_px4
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double wrap(double angle)
{
  return std::remainder(angle, 2 * kPi);
}

Vector rotate(const Vector & vector, double angle)
{
  const auto [north, east, down] = vector;
  const auto sine = std::sin(angle);
  const auto cosine = std::cos(angle);
  return {cosine * north - sine * east, sine * north + cosine * east, down};
}

std::array<uint8_t, 3> resets(const px4_msgs::msg::VehicleLocalPosition & local)
{
  return {local.xy_reset_counter, local.z_reset_counter, local.heading_reset_counter};
}

std::optional<double> ned_yaw(const geometry_msgs::msg::Quaternion & q)
{
  const auto norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.02) {
    return std::nullopt;
  }
  const auto sine = 2 * (q.w * q.z + q.x * q.y);
  const auto cosine = 1 - 2 * (q.y * q.y + q.z * q.z);
  if (std::abs(sine) + std::abs(cosine) < 1e-8) {
    return std::nullopt;
  }
  return wrap(kPi / 2 - std::atan2(sine, cosine));
}
}  // namespace

bool finite(const Vector & vector)
{
  return std::all_of(vector.begin(), vector.end(), [](double value) {return std::isfinite(value);});
}

double distance(const Vector & a, const Vector & b)
{
  return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

std::optional<Alignment> Alignment::establish(
  const nav_msgs::msg::Odometry & odometry, const px4_msgs::msg::VehicleLocalPosition & local,
  bool world_enu)
{
  const auto & linear = odometry.twist.twist.linear;
  const auto & pose = odometry.pose.pose;
  const auto yaw = ned_yaw(pose.orientation);
  const Vector position = ned_vector(pose.position);
  if (!yaw || !std::isfinite(local.heading) || !finite(position) ||
    !finite({local.x, local.y, local.z}) ||
    !(std::hypot(linear.x, linear.y, linear.z) <= 0.25) ||
    !(std::hypot(local.vx, local.vy, local.vz) <= 0.25))
  {
    return std::nullopt;
  }
  // On a surveyed ENU track both position frames already share geographic
  // north. Rotating the whole route by initial compass bias accumulates drift.
  const auto heading = world_enu ? 0.0 : wrap(local.heading - *yaw);
  const auto rotated = rotate(position, heading);
  return Alignment{
    heading, {local.x - rotated[0], local.y - rotated[1], local.z - rotated[2]}, resets(local)};
}

Vector Alignment::transform(const Vector & position) const
{
  auto target = rotate(position, heading);
  for (std::size_t axis = 0; axis < target.size(); ++axis) {
    target[axis] += translation[axis];
  }
  return target;
}

bool Alignment::consistent(
  const nav_msgs::msg::Odometry & odometry, const px4_msgs::msg::VehicleLocalPosition & local,
  double position_tolerance, double heading_tolerance) const
{
  const auto & pose = odometry.pose.pose;
  const auto yaw = ned_yaw(pose.orientation);
  return yaw && reset_counters == resets(local) &&
         distance(transform(ned_vector(pose.position)), {local.x, local.y, local.z}) <=
         position_tolerance &&
         std::abs(wrap(*yaw + heading - local.heading)) <= heading_tolerance;
}

bool Trajectory::load(
  const forestpilot_interfaces::msg::TrajectoryCandidate & message, std::string_view frame)
{
  count = 0;
  const auto start_ns = stamp_ns(message.header.stamp);
  const auto expiry_ns = stamp_ns(message.expires_at);
  if (frame.empty() || message.header.frame_id != frame || message.trajectory_id == 0 ||
    message.map_revision == 0 || start_ns <= 0 || expiry_ns <= start_ns ||
    message.points.size() < 2 || message.points.size() > samples.size())
  {
    return false;
  }

  int64_t previous = -1;
  for (std::size_t index = 0; index < message.points.size(); ++index) {
    const auto & point = message.points[index];
    const auto offset = stamp_ns(point.time_from_start);
    const auto position = ned_vector(point.pose.position);
    const auto linear_velocity = ned_vector(point.linear_velocity);
    const auto yaw = ned_yaw(point.pose.orientation);
    if (offset <= previous || (index == 0 && offset != 0) || !yaw ||
      !finite(position) || !finite(linear_velocity) ||
      !finite(ned_vector(point.linear_acceleration)))
    {
      return false;
    }
    samples[index] = {offset, position, linear_velocity, ned_vector(point.linear_acceleration), *yaw};
    previous = offset;
  }
  if (start_ns + previous > expiry_ns) {
    return false;
  }
  id = message.trajectory_id;
  revision = message.map_revision;
  start = start_ns;
  expiry = expiry_ns;
  count = message.points.size();
  return true;
}

bool Trajectory::includes(int64_t now) const
{
  return count >= 2 && start <= now && now < start + samples[count - 1].offset;
}

bool Trajectory::allows(
  const forestpilot_interfaces::msg::NavigationPermission & lease, std::string_view frame,
  int64_t now, int64_t receipt_age, int64_t max_age) const
{
  return lease.map_revision == revision && lease_is_live(lease, frame, now, receipt_age, max_age);
}

bool Trajectory::rebind(
  const forestpilot_interfaces::msg::NavigationPermission & lease, std::string_view frame,
  int64_t now, int64_t max_age)
{
  if (lease.map_revision <= revision || !lease_is_live(lease, frame, now, 0, max_age)) {
    return false;
  }
  revision = lease.map_revision;
  return true;
}

bool Trajectory::lease_is_live(
  const forestpilot_interfaces::msg::NavigationPermission & lease, std::string_view frame,
  int64_t now, int64_t receipt_age, int64_t max_age) const
{
  const auto issued = stamp_ns(lease.header.stamp);
  const auto deadline = stamp_ns(lease.expires_at);
  return includes(now) && lease.granted && lease.trajectory_id == id &&
         lease.header.frame_id == frame &&
         0 < issued && issued <= now && now < deadline && deadline - issued <= max_age &&
         0 <= receipt_age && receipt_age < max_age && deadline <= expiry;
}

bool Trajectory::sample(
  int64_t now, const Alignment & alignment, px4_msgs::msg::TrajectorySetpoint & output,
  Vector * velocity, bool velocity_feedforward, bool acceleration_feedforward) const
{
  if (!includes(now)) {
    return false;
  }
  const auto elapsed = now - start;
  const auto next = std::upper_bound(
    samples.begin(), samples.begin() + count, elapsed,
    [](int64_t time, const Sample & value) {return time < value.offset;});
  const auto & first = *(next - 1);
  const auto fraction = static_cast<double>(elapsed - first.offset) /
    static_cast<double>(next->offset - first.offset);
  Vector position{};
  for (std::size_t axis = 0; axis < position.size(); ++axis) {
    const auto delta = next->position[axis] - first.position[axis];
    position[axis] = first.position[axis] + fraction * delta;
    if (velocity) {
      (*velocity)[axis] = delta * kNsPerSecond / (next->offset - first.offset);
    }
  }
  const auto target = alignment.transform(position);
  const auto yaw = wrap(first.yaw + fraction * wrap(next->yaw - first.yaw) + alignment.heading);
  for (double value : target) {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
      return false;
    }
  }
  if (!std::isfinite(yaw)) {
    return false;
  }
  const float nan = std::numeric_limits<float>::quiet_NaN();
  output.timestamp = static_cast<uint64_t>(now / 1000);
  output.position = {
    static_cast<float>(target[0]), static_cast<float>(target[1]), static_cast<float>(target[2])};
  output.yaw = static_cast<float>(yaw);
  output.velocity.fill(nan);
  const auto interpolate = [&](const Vector & from, const Vector & to, auto & values) {
    Vector planned{};
    for (std::size_t axis = 0; axis < planned.size(); ++axis) {
      planned[axis] = from[axis] + fraction * (to[axis] - from[axis]);
    }
    const auto feedforward = rotate(planned, alignment.heading);
    for (std::size_t axis = 0; axis < feedforward.size(); ++axis) {
      const auto value = feedforward[axis];
      if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
        return false;
      }
      values[axis] = static_cast<float>(value);
    }
    return true;
  };
  output.acceleration.fill(nan);
  if (velocity_feedforward && !interpolate(first.linear_velocity, next->linear_velocity, output.velocity)) {
    return false;
  }
  if (acceleration_feedforward &&
    !interpolate(first.linear_acceleration, next->linear_acceleration, output.acceleration))
  {
    return false;
  }
  output.jerk.fill(nan);
  output.yawspeed = nan;
  return true;
}

bool Trajectory::continuous_with(
  const Trajectory & next, int64_t now, const Alignment & alignment) const
{
  px4_msgs::msg::TrajectorySetpoint outgoing, incoming;
  Vector outgoing_velocity, incoming_velocity;
  return revision == next.revision && id < next.id && sample(now, alignment, outgoing, &outgoing_velocity) &&
         next.sample(now, alignment, incoming, &incoming_velocity) &&
         distance({outgoing.position[0], outgoing.position[1], outgoing.position[2]},
                  {incoming.position[0], incoming.position[1], incoming.position[2]}) <= 0.1 &&
         std::abs(wrap(incoming.yaw - outgoing.yaw)) <= 0.1 &&
         distance(outgoing_velocity, incoming_velocity) <= 0.2;
}

bool BoundPermission::receive(
  PermissionReceipt incoming, const Trajectory & trajectory, std::string_view frame,
  int64_t now, int64_t max_age, int64_t early_window)
{
  const bool granted = incoming.message->granted;
  if (current.message &&
    (incoming.stamp < current.stamp || (incoming.stamp == current.stamp && granted)))
  {
    return false;
  }
  if (granted && incoming.stamp > now && incoming.stamp - now <= early_window &&
    trajectory.allows(*incoming.message, frame, incoming.stamp, 0, max_age))
  {
    if (!pending.message || incoming.stamp > pending.stamp) {
      pending = std::move(incoming);
    }
    return false;
  }
  if (!granted || incoming.stamp >= pending.stamp) {
    pending = {};
  }
  current = std::move(incoming);
  return true;
}

void BoundPermission::activate(const Trajectory & trajectory, int64_t now)
{
  if (pending.message && pending.stamp <= now) {
    if (pending.message->trajectory_id == trajectory.id &&
      pending.message->map_revision == trajectory.revision && pending.stamp > current.stamp)
    {
      current = std::move(pending);
    }
    pending = {};
  }
}

void BoundPermission::bind(PermissionReceipt receipt)
{
  current = std::move(receipt);
  pending = {};
}

}  // namespace forestpilot_px4
