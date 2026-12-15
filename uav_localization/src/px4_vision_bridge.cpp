// Connects a lidar-inertial odometry (DLIO, direct_lidar_inertial_odometry) to PX4, for flight
// without GPS:
// - PX4's IMU (/fmu/out/sensor_combined) out as sensor_msgs/Imu (~/imu), on ROS time, for the
//   odometry;
// - the odometry's pose (nav_msgs/Odometry) in as PX4 vision odometry
//   (/fmu/in/vehicle_visual_odometry): NED, its north set by initial_heading, timestamp_sample on
//   PX4's clock;
// - unless the odometry slips (SlipGuard, slip_guard.hpp): against PX4's estimate, while EKF2
//   has a second aid (optical flow), a pose that jumps away from it stops the poses until the
//   odometry agrees with PX4 again, then they go on re-anchored where PX4's estimate is;
// - the site's global origin to PX4 until it accepts it (without GPS PX4 has none, and its
//   Takeoff mode never ends).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "uav_localization/frames.hpp"
#include "uav_localization/slip_guard.hpp"

namespace uav_localization
{

namespace
{
constexpr uint8_t kComponent = 197;   // MAVLink component id of this node's commands
int64_t toUs(const rclcpp::Time & t) {return t.nanoseconds() / 1000;}
}  // namespace

class Px4VisionBridge : public rclcpp::Node
{
public:
  explicit Px4VisionBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("px4_vision_bridge", options)
  {
    imu_frame_ = declare_parameter<std::string>("imu_frame", "dlio_imu");
    // The heading the vehicle faces when the odometry starts [deg from north, clockwise]: the
    // odometry's x axis, so its north. The GPS-denied setup flies without the magnetometer
    // (next to steel, or with a field that does not match PX4's model, it is wrong): set it
    // for the site, as the vehicle is placed.
    heading_ = declare_parameter("initial_heading", 0.0);
    position_std_ = declare_parameter("position_std", 0.05);
    orientation_std_ = declare_parameter("orientation_std", 0.02);
    // An odometry message older than this when it arrives is not passed on [s].
    max_age_ = declare_parameter("max_age", 0.3);
    guard_enabled_ = declare_parameter("guard.enabled", true);
    SlipGuardConfig gc;
    gc.max_jump = declare_parameter("guard.max_jump", gc.max_jump);
    gc.max_yaw_jump = declare_parameter("guard.max_yaw_jump", gc.max_yaw_jump);
    gc.time_constant = declare_parameter("guard.time_constant", gc.time_constant);
    gc.resume_after = declare_parameter("guard.resume_after", gc.resume_after);
    gc.resume_tolerance = declare_parameter("guard.resume_tolerance", gc.resume_tolerance);
    gc.resume_yaw_tolerance = declare_parameter("guard.resume_yaw_tolerance", gc.resume_yaw_tolerance);
    guard_ = SlipGuard(gc);

    const auto px4_qos = rclcpp::SensorDataQoS().keep_last(100);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("~/imu", rclcpp::SensorDataQoS().keep_last(200));
    imu_sub_ = create_subscription<px4_msgs::msg::SensorCombined>(
      declare_parameter<std::string>("px4.sensor_combined", "/fmu/out/sensor_combined"), px4_qos,
      [this](px4_msgs::msg::SensorCombined::ConstSharedPtr m) {imuCallback(*m);});
    px4_pub_ = create_publisher<px4_msgs::msg::VehicleOdometry>(
      declare_parameter<std::string>("px4.visual_odometry", "/fmu/in/vehicle_visual_odometry"), 10);
    if (guard_enabled_) {
      local_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        declare_parameter<std::string>("px4.local_position", "/fmu/out/vehicle_local_position"),
        px4_qos, [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr m) {
          if (!m->xy_valid || !m->z_valid) {return;}
          estimates_.push_back(Estimate{static_cast<int64_t>(m->timestamp_sample),
              Eigen::Vector3d(m->x, m->y, m->z), m->heading,
              m->xy_reset_counter + 256 * (m->z_reset_counter + 256 * m->heading_reset_counter)});
          while (estimates_.size() > 200) {estimates_.pop_front();}
        });
      flags_sub_ = create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
        declare_parameter<std::string>("px4.estimator_status_flags", "/fmu/out/estimator_status_flags"),
        px4_qos, [this](px4_msgs::msg::EstimatorStatusFlags::ConstSharedPtr m) {
          flow_aiding_ = m->cs_opt_flow;
        });
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter<std::string>("odometry", "/dlio/odom_node/odom"), 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {odometryCallback(*m);});

    global_origin_ = declare_parameter<std::vector<double>>("px4.global_origin", std::vector<double>{});
    if (!global_origin_.empty()) {
      if (global_origin_.size() != 3) {
        throw std::invalid_argument("px4.global_origin: [latitude, longitude, altitude] or []");
      }
      command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
        declare_parameter<std::string>("px4.vehicle_command", "/fmu/in/vehicle_command"), 10);
      ack_sub_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(
        declare_parameter<std::string>("px4.vehicle_command_ack", "/fmu/out/vehicle_command_ack"),
        rclcpp::SensorDataQoS().keep_last(10),
        [this](px4_msgs::msg::VehicleCommandAck::ConstSharedPtr m) {
          if (m->command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN &&
          m->target_component == kComponent && !origin_accepted_)
          {
            origin_accepted_ =
            m->result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            RCLCPP_INFO(get_logger(), "PX4 %s the global origin (%.7f, %.7f, %.1f m)",
                        origin_accepted_ ? "accepted" : "refused", global_origin_[0],
                        global_origin_[1], global_origin_[2]);
          }
        });
      origin_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {sendGlobalOrigin();});
    }
    report_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {report();});
  }

private:
  void imuCallback(const px4_msgs::msg::SensorCombined & msg)
  {
    const rclcpp::Time now = get_clock()->now();
    if (now.nanoseconds() == 0) {
      return;   // no /clock yet
    }
    // PX4's clock against ROS's: the sample's PX4 time minus the time it arrived is the offset
    // less the transport delay, so the largest of the last few is the closest to it.
    offsets_.push_back(static_cast<int64_t>(msg.timestamp) - toUs(now));
    if (offsets_.size() > 200) {offsets_.pop_front();}
    offset_us_ = *std::max_element(offsets_.begin(), offsets_.end());
    const rclcpp::Time sampled((static_cast<int64_t>(msg.timestamp) - *offset_us_) * 1000,
                               now.get_clock_type());
    if (last_imu_ && sampled <= *last_imu_) {
      return;   // out of order
    }
    last_imu_ = sampled;

    // Published as a unique_ptr: loaded with DLIO in one container (intra-process comms), the
    // message itself reaches it, 250 times a second, without a copy or serialization.
    auto msg_out = std::make_unique<sensor_msgs::msg::Imu>();
    auto & imu = *msg_out;
    imu.header.stamp = sampled;
    imu.header.frame_id = imu_frame_;
    const Eigen::Vector3d w = frdToFlu(Eigen::Vector3d(msg.gyro_rad[0], msg.gyro_rad[1], msg.gyro_rad[2]));
    const Eigen::Vector3d a = frdToFlu(Eigen::Vector3d(
        msg.accelerometer_m_s2[0], msg.accelerometer_m_s2[1], msg.accelerometer_m_s2[2]));
    imu.angular_velocity.x = w.x();
    imu.angular_velocity.y = w.y();
    imu.angular_velocity.z = w.z();
    imu.linear_acceleration.x = a.x();
    imu.linear_acceleration.y = a.y();
    imu.linear_acceleration.z = a.z();
    imu.orientation_covariance[0] = -1.0;   // no orientation
    imu_pub_->publish(std::move(msg_out));
    ++imus_;
    gyro_.emplace_back(static_cast<int64_t>(msg.timestamp),
                       Eigen::Vector3d(msg.gyro_rad[0], msg.gyro_rad[1], msg.gyro_rad[2]));
    while (gyro_.size() > 500) {gyro_.pop_front();}   // 2 s at 250 Hz
  }

  void odometryCallback(const nav_msgs::msg::Odometry & msg)
  {
    if (!offset_us_) {
      return;
    }
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    const double age = (get_clock()->now() - stamp).seconds();
    if (age > max_age_) {
      ++stale_;
      return;
    }
    Eigen::Isometry3d pose;
    tf2::fromMsg(msg.pose.pose, pose);
    Eigen::Vector3d p_raw;
    Eigen::Quaterniond q_raw;
    nwuToNed(odomToNwu(pose, heading_), p_raw, q_raw);
    Eigen::Vector3d p = p_raw;
    Eigen::Quaterniond q = q_raw;
    guard_.correct(p, q);
    const int64_t t_px4 = toUs(stamp) + *offset_us_;
    const bool pass = !guard_enabled_ || checkSlip(t_px4, p, q);
    p = p_raw;   // the correction may have changed (re-anchored)
    q = q_raw;
    guard_.correct(p, q);
    int64_t t_send = t_px4;
    if (pass) {
      last_passed_ = Attitude{t_px4, q};
      hold_.reset();
    } else {
      // Held: no position, but an attitude for EKF2's heading. Without one its heading has no
      // aid (no magnetometer) and drifted by up to 30 deg in a 20 s hold, the flow's velocity
      // turned with it. Not the odometry's, which may be slipping too (sent turned back by the
      // slip's turn, EKF2 reset its heading onto it five times and flew 30 m off): the last
      // passed attitude, which EKF2's agreed with, carried on by PX4's gyro.
      if (!last_passed_) {
        ++held_;
        return;
      }
      if (!hold_) {hold_ = *last_passed_;}
      for (const auto & g : gyro_) {
        if (g.first <= hold_->t_us) {continue;}
        hold_->q = integrateBodyRate(hold_->q, g.second, 1e-6 * static_cast<double>(g.first - hold_->t_us));
        hold_->t_us = g.first;
      }
      q = hold_->q;
      t_send = hold_->t_us;
    }

    auto out = std::make_unique<px4_msgs::msg::VehicleOdometry>();
    auto & m = *out;
    m.timestamp = 0;   // set by PX4's bridge on arrival
    m.timestamp_sample = static_cast<uint64_t>(std::max<int64_t>(0, t_send));
    m.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    if (pass) {
      m.position = {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
    } else {
      m.position = {nan, nan, nan};   // EKF2 fuses no position from it, only the heading
    }
    m.q = {static_cast<float>(q.w()), static_cast<float>(q.x()), static_cast<float>(q.y()),
           static_cast<float>(q.z())};
    m.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
    m.velocity = {nan, nan, nan};
    m.angular_velocity = {nan, nan, nan};
    const float pv = static_cast<float>(position_std_ * position_std_);
    const float ov = static_cast<float>(orientation_std_ * orientation_std_);
    m.position_variance = pass ? std::array<float, 3>{pv, pv, pv} : std::array<float, 3>{nan, nan, nan};
    m.orientation_variance = {ov, ov, ov};
    m.velocity_variance = {nan, nan, nan};
    m.reset_counter = reset_counter_;
    m.quality = 0;
    px4_pub_->publish(std::move(out));
    if (!pass) {
      ++held_;
      return;
    }
    ++sent_;
    age_sum_ += age;
    last_ned_ = p;
  }

  /// Whether to pass the position (NED, corrected) on: false while the guard holds.
  bool checkSlip(int64_t t_px4, const Eigen::Vector3d & p, const Eigen::Quaterniond & q)
  {
    // PX4's estimate at the pose's time: between two samples, or the newest if it is at most
    // 30 ms older (the scan's time is the start of a 100 ms sweep: usually bracketed).
    std::optional<Estimate> e;
    for (auto it = estimates_.rbegin(); it != estimates_.rend(); ++it) {
      if (it->t_us > t_px4) {continue;}
      if (it == estimates_.rbegin()) {
        if (t_px4 - it->t_us <= 30000) {e = *it;}
      } else {
        const Estimate & b = *std::prev(it);
        const double f = static_cast<double>(t_px4 - it->t_us) / static_cast<double>(b.t_us - it->t_us);
        e = Estimate{t_px4, it->position + f * (b.position - it->position), b.heading, b.resets};
      }
      break;
    }
    if (!e || (!flow_aiding_ && !guard_.holding())) {
      // Nothing to compare with, or nothing for PX4 to compare with: EKF2's estimate is the
      // odometry itself. Pass while not holding; while holding, PX4 flies on what it has.
      return !guard_.holding();
    }
    const bool px4_reset = last_resets_ && *last_resets_ != e->resets;
    last_resets_ = e->resets;
    const auto event = guard_.update(1e-6 * static_cast<double>(t_px4), p, headingNed(q),
                                     e->position, e->heading, px4_reset);
    if (event == SlipGuard::Event::Slip) {
      const Eigen::Vector3d & d = guard_.slipShift();
      RCLCPP_WARN(get_logger(), "Odometry slipped: moved (%.2f, %.2f, %.2f) m and turned %.1f deg "
                  "against PX4's estimate (NED %.2f, %.2f, %.2f, heading %.1f deg): holding its "
                  "position back, PX4 flies on optical flow and its gyro", d.x(), d.y(), d.z(),
                  guard_.slipYaw() * 180.0 / M_PI, e->position.x(), e->position.y(),
                  e->position.z(), e->heading * 180.0 / M_PI);
    } else if (event == SlipGuard::Event::Resume) {
      ++reset_counter_;
      RCLCPP_WARN(get_logger(), "Odometry follows PX4's estimate again: passing it on, "
                  "re-anchored at NED (%.2f, %.2f, %.2f)", e->position.x(), e->position.y(),
                  e->position.z());
    }
    return !guard_.holding();
  }

  void sendGlobalOrigin()
  {
    if (origin_accepted_) {
      origin_timer_->cancel();
      return;
    }
    px4_msgs::msg::VehicleCommand c;
    c.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN;
    c.param5 = global_origin_[0];
    c.param6 = global_origin_[1];
    c.param7 = static_cast<float>(global_origin_[2]);
    c.target_system = 1;
    c.target_component = 1;
    c.source_system = 1;
    c.source_component = kComponent;   // its ack is ours, not the controller's (component 1)
    c.from_external = true;
    c.timestamp = 0;
    command_pub_->publish(c);
  }

  void report()
  {
    RCLCPP_INFO(get_logger(),
                "%d IMU samples out, %d poses to PX4 (%.0f ms old on arrival), %d too old, %d held "
                "back (slips %d, re-anchored %d); at NED (%.2f, %.2f, %.2f)", imus_, sent_,
                sent_ ? 1000.0 * age_sum_ / sent_ : 0.0, stale_, held_, guard_.slips(),
                guard_.resumes(), last_ned_.x(), last_ned_.y(), last_ned_.z());
    imus_ = sent_ = stale_ = held_ = 0;
    age_sum_ = 0.0;
  }

  struct Attitude
  {
    int64_t t_us;                // PX4 time
    Eigen::Quaterniond q;        // FRD -> NED
  };

  struct Estimate
  {
    int64_t t_us;                // PX4 time of the sample
    Eigen::Vector3d position;    // NED
    double heading;
    int resets;                  // its reset counters, together
  };

  std::string imu_frame_;
  double heading_, position_std_, orientation_std_, max_age_;
  bool guard_enabled_{true};
  SlipGuard guard_;
  std::deque<Estimate> estimates_;
  bool flow_aiding_{false};
  std::optional<int> last_resets_;
  std::deque<std::pair<int64_t, Eigen::Vector3d>> gyro_;   // PX4 time, FRD rate
  std::optional<Attitude> last_passed_, hold_;
  uint8_t reset_counter_{0};
  std::deque<int64_t> offsets_;
  std::optional<int64_t> offset_us_;
  std::optional<rclcpp::Time> last_imu_;
  std::vector<double> global_origin_;
  bool origin_accepted_{false};
  int imus_{0}, sent_{0}, stale_{0}, held_{0};
  double age_sum_{0.0};
  Eigen::Vector3d last_ned_{Eigen::Vector3d::Zero()};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr px4_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_sub_;
  rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr flags_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp::TimerBase::SharedPtr origin_timer_, report_timer_;
};

}  // namespace uav_localization

RCLCPP_COMPONENTS_REGISTER_NODE(uav_localization::Px4VisionBridge)
