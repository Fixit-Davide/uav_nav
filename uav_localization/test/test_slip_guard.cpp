#include <gtest/gtest.h>

#include <cmath>

#include "uav_localization/slip_guard.hpp"

using uav_localization::headingNed;
using uav_localization::SlipGuard;

namespace
{
using Event = SlipGuard::Event;

Eigen::Quaterniond yawQ(double yaw)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
}

// One step: the odometry's raw pose corrected, then checked against PX4's.
Event step(SlipGuard & g, double t, Eigen::Vector3d p, double yaw, const Eigen::Vector3d & px4,
           double px4_yaw, bool reset = false)
{
  Eigen::Quaterniond q = yawQ(yaw);
  g.correct(p, q);
  return g.update(t, p, headingNed(q), px4, px4_yaw, reset);
}
}  // namespace

TEST(SlipGuard, FollowsAnOdometryThatAgrees)
{
  // Flying north at 1.5 m/s for 20 s, odometry and PX4 4 cm apart with 2 cm of noise.
  SlipGuard g;
  for (int i = 0; i < 200; ++i) {
    const double t = 0.1 * i;
    const Eigen::Vector3d truth(1.5 * t, 0.0, -2.0);
    const Eigen::Vector3d noise(0.02 * std::sin(7.0 * t), 0.02 * std::cos(5.0 * t), 0.0);
    EXPECT_EQ(step(g, t, truth + Eigen::Vector3d(0.04, 0, 0) + noise, 0.0, truth, 0.0), Event::None);
  }
  EXPECT_FALSE(g.holding());
  EXPECT_EQ(g.slips(), 0);
}

TEST(SlipGuard, HoldsAJumpThenReanchorsOnPx4)
{
  SlipGuard g;
  const Eigen::Vector3d px4(5.0, 2.0, -2.0);
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(step(g, 0.1 * i, px4, 0.3, px4, 0.3), Event::None);
  }
  // The odometry jumps 0.8 m east and stays there, PX4 hovers where it is.
  const Eigen::Vector3d slipped = px4 + Eigen::Vector3d(0.0, 0.8, 0.0);
  EXPECT_EQ(step(g, 2.0, slipped, 0.3, px4, 0.3), Event::Slip);
  EXPECT_TRUE(g.holding());
  Event e = Event::None;
  double t = 2.1;
  for (; t < 6.0 && e == Event::None; t += 0.1) {
    e = step(g, t, slipped, 0.3, px4, 0.3);
    if (e == Event::None) {EXPECT_TRUE(g.holding());}
  }
  EXPECT_EQ(e, Event::Resume);
  EXPECT_NEAR(t, 5.1, 0.11);   // 3 s after it held still
  EXPECT_FALSE(g.holding());
  // Corrected, the slipped odometry is where PX4 is; it moves on with it.
  Eigen::Vector3d p = slipped + Eigen::Vector3d(1.0, 0.0, 0.0);
  Eigen::Quaterniond q = yawQ(0.3);
  g.correct(p, q);
  EXPECT_NEAR((p - (px4 + Eigen::Vector3d(1.0, 0.0, 0.0))).norm(), 0.0, 1e-9);
  EXPECT_NEAR(headingNed(q), 0.3, 1e-9);
}

TEST(SlipGuard, AHeadingSlipIsTurnedBack)
{
  SlipGuard g;
  const Eigen::Vector3d px4(0.0, 0.0, -2.0);
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(step(g, 0.1 * i, px4, 0.0, px4, 0.0), Event::None);
  }
  // The odometry turns 0.3 rad (and so is 0.5 m off), PX4 does not.
  const Eigen::Vector3d slipped(0.3, 0.4, -2.0);
  EXPECT_EQ(step(g, 2.0, slipped, 0.3, px4, 0.0), Event::Slip);
  Event e = Event::None;
  for (double t = 2.1; t < 6.0 && e == Event::None; t += 0.1) {
    e = step(g, t, slipped, 0.3, px4, 0.0);
  }
  ASSERT_EQ(e, Event::Resume);
  // Moving 2 m forward in the odometry's (turned) frame is 2 m north for PX4.
  Eigen::Vector3d p = slipped + Eigen::Vector3d(2.0 * std::cos(0.3), 2.0 * std::sin(0.3), 0.0);
  Eigen::Quaterniond q = yawQ(0.3);
  g.correct(p, q);
  EXPECT_NEAR(p.x(), 2.0, 1e-9);
  EXPECT_NEAR(p.y(), 0.0, 1e-9);
  EXPECT_NEAR(p.z(), -2.0, 1e-9);
  EXPECT_NEAR(headingNed(q), 0.0, 1e-9);
}

TEST(SlipGuard, KeepsHoldingWhileTheOdometryRunsAway)
{
  SlipGuard g;
  const Eigen::Vector3d px4(0.0, 0.0, -2.0);
  for (int i = 0; i < 20; ++i) {
    step(g, 0.1 * i, px4, 0.0, px4, 0.0);
  }
  // 1 m/s away from PX4 for 20 s: never still for 3 s.
  for (int i = 0; i < 200; ++i) {
    const double t = 2.0 + 0.1 * i;
    const Event e = step(g, t, px4 + Eigen::Vector3d(0.5 + 0.1 * i, 0, 0), 0.0, px4, 0.0);
    EXPECT_NE(e, Event::Resume);
  }
  EXPECT_TRUE(g.holding());
  EXPECT_EQ(g.slips(), 1);
}

TEST(SlipGuard, APx4ResetIsNotASlip)
{
  SlipGuard g;
  for (int i = 0; i < 20; ++i) {
    step(g, 0.1 * i, Eigen::Vector3d(0, 0, -2), 0.0, Eigen::Vector3d(0, 0, -2), 0.0);
  }
  // PX4 moves its estimate 1 m (a reset): the offset's new value is the reference.
  EXPECT_EQ(step(g, 2.0, Eigen::Vector3d(0, 0, -2), 0.0, Eigen::Vector3d(1, 0, -2), 0.0, true),
            Event::None);
  EXPECT_EQ(step(g, 2.1, Eigen::Vector3d(0, 0, -2), 0.0, Eigen::Vector3d(1, 0, -2), 0.0), Event::None);
  EXPECT_FALSE(g.holding());
}

TEST(SlipGuard, ReanchorsOnTheSlipsTurnNotPx4sDriftedHeading)
{
  // While held, PX4's heading (no aid) drifts 0.04 rad; the odometry's turn is still 0.2 rad.
  SlipGuard g;
  const Eigen::Vector3d px4(0.0, 0.0, -2.0);
  for (int i = 0; i < 20; ++i) {
    step(g, 0.1 * i, px4, 0.0, px4, 0.0);
  }
  ASSERT_EQ(step(g, 2.0, px4 + Eigen::Vector3d(0, 0.5, 0), 0.2, px4, 0.0), Event::Slip);
  EXPECT_NEAR(g.slipYaw(), 0.2, 1e-9);
  Event e = Event::None;
  for (double t = 2.1; t < 7.0 && e == Event::None; t += 0.1) {
    const double drift = std::min(0.04, 0.04 * (t - 2.0));
    e = step(g, t, px4 + Eigen::Vector3d(0, 0.5, 0), 0.2, px4, drift);
  }
  ASSERT_EQ(e, Event::Resume);
  Eigen::Vector3d p = px4 + Eigen::Vector3d(0, 0.5, 0);
  Eigen::Quaterniond q = yawQ(0.2);
  g.correct(p, q);
  EXPECT_NEAR(headingNed(q), 0.0, 1e-9);   // the true heading, not PX4's 0.04
  EXPECT_NEAR((p - px4).norm(), 0.0, 1e-9);
}

TEST(SlipGuard, ReanchorsWhileMovingWithATurnedOdometry)
{
  // The odometry slips 0.3 rad about the start and 1 m, then tracks again while the vehicle
  // flies north at 1 m/s: in the odometry's frame it flies 0.3 rad off north.
  SlipGuard g;
  for (int i = 0; i < 20; ++i) {
    const Eigen::Vector3d px4(0.1 * i, 0.0, -2.0);
    step(g, 0.1 * i, px4, 0.0, px4, 0.0);
  }
  const Eigen::AngleAxisd slip(0.3, Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d jump(0.0, 1.0, 0.0);
  Event e = Event::None;
  int slips = 0;
  double resumed_at = -1.0;
  for (int i = 20; i < 100 && resumed_at < 0; ++i) {
    const double t = 0.1 * i;
    const Eigen::Vector3d px4(0.1 * i, 0.0, -2.0);
    e = step(g, t, slip * px4 + jump, 0.3, px4, 0.0);
    slips += e == Event::Slip;
    if (e == Event::Resume) {resumed_at = t;}
  }
  EXPECT_EQ(slips, 1);
  EXPECT_NEAR(resumed_at, 5.0, 0.11);   // 3 s after the slip, moving all along
  // 10 m further on, corrected, the odometry is where PX4 is.
  const Eigen::Vector3d px4(20.0, 0.0, -2.0);
  Eigen::Vector3d p = slip * px4 + jump;
  Eigen::Quaterniond q = yawQ(0.3);
  g.correct(p, q);
  EXPECT_NEAR((p - px4).norm(), 0.0, 1e-9);
  EXPECT_NEAR(headingNed(q), 0.0, 1e-9);
}
