#include "trajectory.hpp"

#include <cmath>
#include <limits>
#include <memory>

#include "gtest/gtest.h"

namespace forestpilot_px4
{
namespace
{
using Candidate = forestpilot_interfaces::msg::TrajectoryCandidate;
using Permission = forestpilot_interfaces::msg::NavigationPermission;

Candidate candidate()
{
  Candidate message;
  message.header.set__frame_id("odom");
  message.header.stamp.sec = 1;
  message.expires_at.sec = 2;
  message.trajectory_id = 10;
  message.map_revision = 17;
  message.points.resize(2);
  message.points[0].pose.orientation.w = 1.0;
  message.points[1].pose.orientation.w = -1.0;
  message.points[1].time_from_start.sec = 1;
  return message;
}

PermissionReceipt receipt(
  int32_t issued_ns, int32_t expires_ns, int64_t received, bool granted = true)
{
  auto lease = std::make_shared<Permission>();
  lease->header.set__frame_id("odom");
  lease->header.stamp.set__sec(1).set__nanosec(issued_ns);
  lease->expires_at.set__sec(1).set__nanosec(expires_ns);
  lease->set__trajectory_id(10).set__map_revision(17).set__granted(granted);
  return {lease, stamp_ns(lease->header.stamp), received};
}

TEST(BoundPermission, KeepsCurrentGrantUntilAnEarlyRenewalCanBeUsed)
{
  constexpr auto max_age = 250'000'000LL;
  constexpr auto window = 50'000'000LL;
  constexpr auto tick = 1'100'000'000LL;
  constexpr auto ready = 1'104'000'000LL;
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(candidate(), "odom"));
  BoundPermission authority;
  ASSERT_TRUE(authority.receive(receipt(20'000'000, 220'000'000, 400), trajectory, "odom",
    tick, max_age, window));
  EXPECT_FALSE(authority.receive(receipt(104'000'000, 304'000'000, 500), trajectory, "odom",
    tick, max_age, window));
  ASSERT_TRUE(authority.pending.message);
  ASSERT_TRUE(authority.current.message);
  EXPECT_FALSE(trajectory.allows(*authority.pending.message, "odom", tick, 0, max_age));
  EXPECT_TRUE(trajectory.allows(*authority.current.message, "odom", tick, 100, max_age));
  EXPECT_EQ(authority.current.received, 400);

  authority.activate(trajectory, ready - 1);
  EXPECT_EQ(authority.current.received, 400);
  authority.activate(trajectory, ready);
  EXPECT_TRUE(trajectory.allows(*authority.current.message, "odom", ready, 0, max_age));
  EXPECT_EQ(authority.current.received, 500);
  EXPECT_FALSE(authority.pending.message);
}

TEST(BoundPermission, HoldsThePriorDeadlineAndDiscardsQueuedRenewalOnDenial)
{
  constexpr auto max_age = 250'000'000LL;
  constexpr auto window = 50'000'000LL;
  constexpr auto tick = 1'100'000'000LL;
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(candidate(), "odom"));
  BoundPermission authority;
  ASSERT_TRUE(authority.receive(receipt(20'000'000, 102'000'000, 400), trajectory, "odom",
    tick, max_age, window));
  EXPECT_FALSE(authority.receive(receipt(104'000'000, 304'000'000, 500), trajectory, "odom",
    tick, max_age, window));
  authority.activate(trajectory, tick + 2'000'000);
  EXPECT_FALSE(trajectory.allows(*authority.current.message, "odom", tick + 2'000'000, 100, max_age));
  ASSERT_TRUE(authority.receive(receipt(103'000'000, 103'000'000, 600, false), trajectory, "odom",
    tick + 2'000'000, max_age, window));
  authority.activate(trajectory, tick + 4'000'000);
  EXPECT_FALSE(authority.current.message->granted);
  EXPECT_FALSE(authority.pending.message);
}

TEST(BoundPermission, DoesNotReuseRenewalsAcrossMapBindings)
{
  constexpr auto max_age = 250'000'000LL;
  constexpr auto window = 50'000'000LL;
  constexpr auto tick = 1'100'000'000LL;
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(candidate(), "odom"));
  BoundPermission authority;
  authority.bind(receipt(20'000'000, 220'000'000, 400));
  EXPECT_FALSE(authority.receive(receipt(104'000'000, 304'000'000, 500), trajectory, "odom",
    tick, max_age, window));

  auto new_map_grant = std::make_shared<Permission>(*authority.current.message);
  new_map_grant->map_revision = 18;
  ASSERT_TRUE(trajectory.rebind(*new_map_grant, "odom", tick, max_age));
  authority.bind({new_map_grant, authority.current.stamp, 600});
  authority.activate(trajectory, tick + 4'000'000);
  EXPECT_EQ(authority.current.message->map_revision, 18u);
  EXPECT_FALSE(authority.pending.message);
}

TEST(Trajectory, AlignsFramesAndInterpolatesAcrossQuaternionSigns)
{
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.position.set__x(1).set__y(2).set__z(3);
  odometry.pose.pose.orientation.w = 1;
  px4_msgs::msg::VehicleLocalPosition local;
  local.set__x(6).set__y(4).set__z(-2).set__heading(0).set__xy_reset_counter(3);
  const auto alignment = Alignment::establish(odometry, local);
  ASSERT_TRUE(alignment);
  ASSERT_TRUE(alignment->consistent(odometry, local, 0.1, 0.1));

  auto message = candidate();
  message.points[0].pose.position = odometry.pose.pose.position;
  message.points[1].pose.position.set__x(2).set__y(2).set__z(3);
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(message, "odom"));
  px4_msgs::msg::TrajectorySetpoint output;
  ASSERT_TRUE(trajectory.sample(1'500'000'000, *alignment, output));
  EXPECT_EQ(output.timestamp, 1'500'000u);
  EXPECT_FLOAT_EQ(output.position[0], 6.5f);
  EXPECT_FLOAT_EQ(output.position[1], 4.0f);
  EXPECT_FLOAT_EQ(output.position[2], -2.0f);
  EXPECT_NEAR(output.yaw, 0.0, 1e-6);
  EXPECT_TRUE(std::isnan(output.velocity[0]));
  EXPECT_TRUE(std::isnan(output.acceleration[0]));
  EXPECT_FALSE(trajectory.sample(2'000'000'000, *alignment, output));
  ++local.xy_reset_counter;
  EXPECT_FALSE(alignment->consistent(odometry, local, 0.1, 0.1));
}

TEST(Trajectory, ValidatesBothLeaseClocksAndExactAuthority)
{
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(candidate(), "odom"));
  Permission lease;
  lease.set__trajectory_id(10).set__map_revision(17).set__granted(true);
  lease.header.frame_id = "odom";
  lease.header.stamp.sec = 1;
  lease.expires_at.set__sec(1).set__nanosec(200'000'000);
  constexpr auto now = 1'100'000'000LL;
  constexpr auto limit = 250'000'000LL;
  EXPECT_TRUE(trajectory.allows(lease, "odom", now, 0, limit));
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, limit, limit));
  EXPECT_FALSE(trajectory.allows(lease, "odom", 1'200'000'000, 0, limit));
  EXPECT_FALSE(trajectory.allows(lease, "relative_map", now, 0, limit));
  lease.expires_at.nanosec = 300'000'000;
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, 0, limit));
  lease.expires_at.nanosec = 200'000'000;
  ++lease.map_revision;
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, 0, limit));
  --lease.map_revision;
  ++lease.trajectory_id;
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, 0, limit));
  --lease.trajectory_id;
  lease.granted = false;
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, 0, limit));
}

TEST(Alignment, SurveyedWorldDoesNotRotatePositionsByCompassBias)
{
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.orientation.w = 1.0;
  px4_msgs::msg::VehicleLocalPosition local;
  local.heading = std::acos(-1.0) / 2 + 0.07;
  local.x = 2.0;
  const auto alignment = Alignment::establish(odometry, local, true);
  ASSERT_TRUE(alignment);
  EXPECT_EQ(alignment->transform({0, 100, 0}), (Vector{2, 100, 0}));
  EXPECT_TRUE(alignment->consistent(odometry, local, 0.5, 0.35));
  local.heading += 0.5;
  EXPECT_FALSE(alignment->consistent(odometry, local, 0.5, 0.35));
}

TEST(Trajectory, InterpolatesVelocityFeedforwardWithoutPositionTranslation)
{
  auto message = candidate();
  message.points[0].linear_velocity.set__x(0.4).set__z(0.2);
  message.points[1].linear_velocity.set__x(0.8).set__z(0.4);
  message.points[0].linear_acceleration.set__x(1.0).set__z(-0.2);
  message.points[1].linear_acceleration.set__x(2.0).set__z(0.4);
  const Alignment alignment{std::acos(-1.0) / 2, {5, 6, 7}, {0, 0, 0}};
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(message, "odom"));
  px4_msgs::msg::TrajectorySetpoint output;
  ASSERT_TRUE(trajectory.sample(1'500'000'000, alignment, output, nullptr, true));
  EXPECT_NEAR(output.velocity[0], -0.6, 1e-6);
  EXPECT_NEAR(output.velocity[1], 0.0, 1e-6);
  EXPECT_NEAR(output.velocity[2], -0.3, 1e-6);
  EXPECT_TRUE(std::isnan(output.acceleration[0]));
  ASSERT_TRUE(trajectory.sample(1'500'000'000, alignment, output, nullptr, true, true));
  EXPECT_NEAR(output.acceleration[0], -1.5, 1e-6);
  EXPECT_NEAR(output.acceleration[1], 0.0, 1e-6);
  EXPECT_NEAR(output.acceleration[2], -0.1, 1e-6);
}

TEST(Trajectory, RejectsInvalidOrUnboundedCandidateBeforeSampling)
{
  Trajectory trajectory;
  auto message = candidate();
  EXPECT_FALSE(trajectory.load(message, "map"));
  message.points[0].time_from_start.nanosec = 1'000'000'000;
  EXPECT_FALSE(trajectory.load(message, "odom"));
  message.points[0].time_from_start.nanosec = 0;
  message.points[1].linear_acceleration.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(trajectory.load(message, "odom"));
  message.points[1].linear_acceleration.x = 0;
  message.points[1].pose.orientation.w = 2;
  EXPECT_FALSE(trajectory.load(message, "odom"));
  message.points[1].pose.orientation.w = 1;
  message.expires_at.sec = 1;
  message.expires_at.nanosec = 100;
  EXPECT_FALSE(trajectory.load(message, "odom"));
  message.expires_at.sec = 2;
  ASSERT_TRUE(trajectory.load(message, "odom"));
  message.points.resize(kMaxSamples + 1);
  EXPECT_FALSE(trajectory.load(message, "odom"));
  EXPECT_FALSE(trajectory.includes(1'100'000'000));
}

TEST(Trajectory, RebindsOnlyAnExactLiveLeaseOnANewerMap)
{
  Trajectory trajectory;
  ASSERT_TRUE(trajectory.load(candidate(), "odom"));
  Permission lease;
  lease.set__trajectory_id(10).set__map_revision(18).set__granted(true);
  lease.header.frame_id = "odom";
  lease.header.stamp.sec = 1;
  lease.expires_at.set__sec(1).set__nanosec(200'000'000);
  constexpr auto now = 1'100'000'000LL;
  constexpr auto age = 250'000'000LL;
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, 0, age));
  EXPECT_FALSE(trajectory.rebind(lease, "other", now, age));
  EXPECT_FALSE(trajectory.rebind(lease, "odom", 1'200'000'000, age));
  ++lease.trajectory_id;
  EXPECT_FALSE(trajectory.rebind(lease, "odom", now, age));
  --lease.trajectory_id;
  ASSERT_TRUE(trajectory.rebind(lease, "odom", now, age));
  EXPECT_TRUE(trajectory.allows(lease, "odom", now, 0, age));
  EXPECT_EQ(trajectory.id, 10u);
  EXPECT_EQ(trajectory.start, kNsPerSecond);
  lease.map_revision = 17;
  EXPECT_FALSE(trajectory.rebind(lease, "odom", now, age));
  EXPECT_FALSE(trajectory.allows(lease, "odom", now, 0, age));
}

TEST(Trajectory, RequiresOverlappingContinuousSetpointsOnTheSameMapForHandoff)
{
  Trajectory active, next;
  const Alignment alignment{0, {0, 0, 0}, {0, 0, 0}};
  const auto original = candidate();
  auto successor = original;
  ++successor.trajectory_id;
  successor.header.stamp.nanosec = 200'000'000;
  successor.expires_at.nanosec = 200'000'000;
  ASSERT_TRUE(active.load(original, "odom"));
  ASSERT_TRUE(next.load(successor, "odom"));
  EXPECT_TRUE(active.continuous_with(next, 1'300'000'000, alignment));
  EXPECT_FALSE(active.continuous_with(next, 1'100'000'000, alignment));
  EXPECT_FALSE(active.continuous_with(next, 2'000'000'000, alignment));
  EXPECT_FALSE(next.continuous_with(active, 1'300'000'000, alignment));

  ++successor.map_revision;
  ASSERT_TRUE(next.load(successor, "odom"));
  EXPECT_FALSE(active.continuous_with(next, 1'300'000'000, alignment));
  --successor.map_revision;
  successor.points[0].pose.position.x = successor.points[1].pose.position.x = 0.3;
  ASSERT_TRUE(next.load(successor, "odom"));
  EXPECT_FALSE(active.continuous_with(next, 1'300'000'000, alignment));
  successor.points[0].pose.position.x = successor.points[1].pose.position.x = 0.0;
  auto & first = successor.points[0].pose.orientation;
  first.set__z(std::sin(0.2)).set__w(std::cos(0.2));
  successor.points[1].pose.orientation = first;
  ASSERT_TRUE(next.load(successor, "odom"));
  EXPECT_FALSE(active.continuous_with(next, 1'300'000'000, alignment));

  successor.points[0].pose.orientation = successor.points[1].pose.orientation = original.points[0].pose.orientation;
  successor.points[0].pose.position.x = -0.05;
  successor.points[1].pose.position.x = 0.45;
  ASSERT_TRUE(next.load(successor, "odom"));
  EXPECT_FALSE(active.continuous_with(next, 1'300'000'000, alignment));
}

}  // namespace
}  // namespace forestpilot_px4
