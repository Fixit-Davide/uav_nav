// Holds back an odometry that slips, against PX4's own estimate. No ROS.
//
// A lidar odometry can slip: a registration that matches the wrong structure moves its pose
// by a metre in one scan, and every pose after is off by as much or runs away. Passed on, PX4
// takes it as fact (5 cm noise). With a second, independent velocity aid in EKF2 (a downward
// optical flow sensor), PX4's estimate does not follow the jump at once: EKF2 rejects the pose
// on its innovation test. But after 1 s of rejections it resets its position to the pose,
// slip and all. So this guard watches the offset between the odometry and PX4's estimate:
// - passing: the offset (position and heading) changes only slowly: EKF2 follows the
//   odometry, its flow pulling it off by 2 cm typically, 0.2 m in 1 % of the poses and 0.4 m at
//   most against the offset's recent value (low-pass, time_constant; an inspection tour,
//   inspection_bridge_4). A change faster than max_jump / max_yaw_jump is a slip: stop passing
//   its position on. PX4 then flies on the flow, and no rejected position is left to reset to
//   (the node still passes an attitude for EKF2's heading: the last one passed, carried on by
//   PX4's gyro);
// - holding: the slip's turn is the heading offset's change when it tripped (PX4's heading
//   is still right then; while holding it has no aid, no magnetometer, and drifts). Turned back
//   by it, the odometry differs from PX4's estimate by a shift; when that shift (and the
//   heading offset) has stayed within resume_tolerance for resume_after seconds, the odometry
//   moves with PX4's estimate again: re-anchor. From then on it is passed on corrected (the turn
//   about the vertical, then the shift) so that it starts where PX4's estimate is, as a reset
//   (PX4 VehicleOdometry reset_counter).
// It can only judge while EKF2 has another aid: without one, EKF2's estimate is the odometry's
// and the offset never changes. The node passes poses through untouched then.
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include <Eigen/Geometry>

namespace uav_localization
{

struct SlipGuardConfig
{
  double max_jump{0.6};               // [m] offset change that is a slip
  double max_yaw_jump{0.1};           // [rad]
  double time_constant{2.0};          // [s] of the offset's low-pass while passing
  double resume_after{3.0};           // [s] the offset holds still before re-anchoring
  double resume_tolerance{0.15};      // [m]
  double resume_yaw_tolerance{0.05};  // [rad]
};

inline double wrapAngle(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

/// Heading of a body FRD -> NED attitude [rad, clockwise from north].
inline double headingNed(const Eigen::Quaterniond & q)
{
  const Eigen::Matrix3d R = q.toRotationMatrix();
  return std::atan2(R(1, 0), R(0, 0));
}

class SlipGuard
{
public:
  enum class Event { None, Slip, Resume };

  explicit SlipGuard(const SlipGuardConfig & config = SlipGuardConfig()) : c_(config) {}

  /// The correction applied to the odometry (identity until the first re-anchoring), NED.
  void correct(Eigen::Vector3d & position, Eigen::Quaterniond & q) const
  {
    const Eigen::AngleAxisd turn(yaw_fix_, Eigen::Vector3d::UnitZ());
    position = turn * position + shift_;
    q = (Eigen::Quaterniond(turn) * q).normalized();
  }

  /// One odometry pose (NED, corrected with correct()) and PX4's estimate at its time.
  /// px4_reset: PX4 moved its estimate (reset counters) since the last call.
  /// Returns Slip when it starts holding, Resume when it re-anchors: correct() changed.
  Event update(double t, const Eigen::Vector3d & position, double heading,
               const Eigen::Vector3d & px4_position, double px4_heading, bool px4_reset)
  {
    const Eigen::Vector3d o = position - px4_position;
    const double dy = wrapAngle(heading - px4_heading);
    if (!holding_) {
      if (!ref_ || px4_reset) {
        ref_ = Ref{t, o, dy};
        return Event::None;
      }
      if ((o - ref_->offset).norm() > c_.max_jump ||
        std::abs(wrapAngle(dy - ref_->yaw)) > c_.max_yaw_jump)
      {
        holding_ = true;
        slip_yaw_ = wrapAngle(dy - ref_->yaw);
        slip_shift_ = o - ref_->offset;
        anchor_ = Ref{t, shiftBack(position, px4_position), dy};
        ++slips_;
        return Event::Slip;
      }
      const double a = std::clamp((t - ref_->t) / c_.time_constant, 0.0, 1.0);
      ref_->offset += a * (o - ref_->offset);
      ref_->yaw = wrapAngle(ref_->yaw + a * wrapAngle(dy - ref_->yaw));
      ref_->t = t;
      return Event::None;
    }
    const Eigen::Vector3d shift = shiftBack(position, px4_position);
    if ((shift - anchor_->offset).norm() > c_.resume_tolerance ||
      std::abs(wrapAngle(dy - anchor_->yaw)) > c_.resume_yaw_tolerance)
    {
      anchor_ = Ref{t, shift, dy};   // still moving against PX4's estimate: start over
      return Event::None;
    }
    if (t - anchor_->t < c_.resume_after) {
      return Event::None;
    }
    // Re-anchor: `position` is already corrected (R p + s); a further turn T back by the
    // slip's turn and the shift d = px4 - T position compose to (T R) p + (T s + d).
    const Eigen::AngleAxisd turn(-slip_yaw_, Eigen::Vector3d::UnitZ());
    yaw_fix_ = wrapAngle(yaw_fix_ - slip_yaw_);
    shift_ = turn * shift_ + shift;
    holding_ = false;
    ref_.reset();
    ++resumes_;
    return Event::Resume;
  }

  bool holding() const {return holding_;}
  double slipYaw() const {return slip_yaw_;}
  /// How far the offset moved when it tripped (NED).
  const Eigen::Vector3d & slipShift() const {return slip_shift_;}
  int slips() const {return slips_;}
  int resumes() const {return resumes_;}

private:
  /// The shift from the odometry turned back by the slip's turn to PX4's estimate.
  Eigen::Vector3d shiftBack(const Eigen::Vector3d & position, const Eigen::Vector3d & px4) const
  {
    return px4 - Eigen::AngleAxisd(-slip_yaw_, Eigen::Vector3d::UnitZ()) * position;
  }

  struct Ref
  {
    double t;
    Eigen::Vector3d offset;
    double yaw;
  };

  SlipGuardConfig c_;
  bool holding_{false};
  std::optional<Ref> ref_, anchor_;
  double yaw_fix_{0.0};
  double slip_yaw_{0.0};
  Eigen::Vector3d slip_shift_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d shift_{Eigen::Vector3d::Zero()};
  int slips_{0}, resumes_{0};
};

}  // namespace uav_localization
