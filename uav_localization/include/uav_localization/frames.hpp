// Frame conversions between the odometry (FLU body, a gravity-aligned frame whose x axis is
// where the vehicle faced at the start), the stack's NWU and PX4's NED / FRD. No ROS.
#pragma once

#include <cmath>

#include <Eigen/Geometry>

namespace uav_localization
{

/// NED <-> NWU and FRD <-> FLU: both flip y and z.
inline Eigen::Matrix3d flipYZ()
{
  return Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
}

/// The odometry frame turned into NWU: its x axis faces `heading_deg` (from north, clockwise).
inline Eigen::Isometry3d odomToNwu(const Eigen::Isometry3d & odom_pose, double heading_deg)
{
  const Eigen::Isometry3d R(Eigen::AngleAxisd(-heading_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()));
  return R * odom_pose;
}

/// A body (FLU) pose in NWU to PX4's NED position and FRD -> NED attitude.
inline void nwuToNed(const Eigen::Isometry3d & nwu, Eigen::Vector3d & position_ned,
                     Eigen::Quaterniond & q_ned_frd)
{
  const Eigen::Matrix3d F = flipYZ();
  position_ned = F * nwu.translation();
  q_ned_frd = Eigen::Quaterniond(F * nwu.linear() * F).normalized();
}

/// An attitude (body -> world) turned on by a body rate `w` [rad/s] for `dt` seconds.
inline Eigen::Quaterniond integrateBodyRate(const Eigen::Quaterniond & q, const Eigen::Vector3d & w,
                                            double dt)
{
  const double angle = w.norm() * dt;
  if (angle < 1e-12) {
    return q;
  }
  return (q * Eigen::Quaterniond(Eigen::AngleAxisd(angle, w.normalized()))).normalized();
}

/// A vector in PX4's body FRD to FLU.
inline Eigen::Vector3d frdToFlu(const Eigen::Vector3d & v)
{
  return flipYZ() * v;
}

}  // namespace uav_localization
