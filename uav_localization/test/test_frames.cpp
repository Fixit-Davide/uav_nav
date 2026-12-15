#include <gtest/gtest.h>

#include <cmath>

#include "uav_localization/frames.hpp"

using uav_localization::integrateBodyRate;
using uav_localization::nwuToNed;
using uav_localization::odomToNwu;

namespace
{
double yawNed(const Eigen::Quaterniond & q)
{
  const Eigen::Matrix3d R = q.toRotationMatrix();
  return std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
}
}  // namespace

TEST(Frames, StartFacingEastFlyingForwardIsEast)
{
  // The vehicle starts facing east (heading 90) and flies 2 m forward (odometry x).
  Eigen::Isometry3d odom = Eigen::Isometry3d::Identity();
  odom.translation() = Eigen::Vector3d(2.0, 0.0, 1.0);
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
  nwuToNed(odomToNwu(odom, 90.0), p, q);
  EXPECT_NEAR(p.x(), 0.0, 1e-9);    // north
  EXPECT_NEAR(p.y(), 2.0, 1e-9);    // east
  EXPECT_NEAR(p.z(), -1.0, 1e-9);   // 1 m up is -1 down
  EXPECT_NEAR(yawNed(q), 90.0, 1e-9);
}

TEST(Frames, TurningLeftInTheOdometryIsAnticlockwiseFromAbove)
{
  // Facing north at the start, then turned 30 deg left (odometry yaw +30, FLU): heading -30.
  Eigen::Isometry3d odom(Eigen::AngleAxisd(30.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()));
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
  nwuToNed(odomToNwu(odom, 0.0), p, q);
  EXPECT_NEAR(yawNed(q), -30.0, 1e-9);
}

TEST(Frames, RollStaysRoll)
{
  // A roll to the right in FRD (positive) is a roll to the right in FLU too (about x).
  Eigen::Isometry3d odom(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()));
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
  nwuToNed(odomToNwu(odom, 0.0), p, q);
  const Eigen::Vector3d rpy = q.toRotationMatrix().eulerAngles(2, 1, 0);
  EXPECT_NEAR(std::abs(rpy.z()), 0.2, 1e-9);
}

TEST(Frames, TheGyroTurnsTheHeading)
{
  // Facing east (FRD -> NED), 0.5 rad/s about the body's down axis for 2 s: 1 rad clockwise.
  Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  for (int i = 0; i < 500; ++i) {
    q = integrateBodyRate(q, Eigen::Vector3d(0.0, 0.0, 0.5), 0.004);
  }
  EXPECT_NEAR(yawNed(q), 90.0 + 180.0 / M_PI, 1e-6);
}
