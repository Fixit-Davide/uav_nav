// Connects a lidar-inertial odometry (DLIO, direct_lidar_inertial_odometry) to PX4, for flight
// without GPS:
// - PX4's IMU (/fmu/out/sensor_combined) out as sensor_msgs/Imu (~/imu), on ROS time, for the
//   odometry;
// - the odometry's pose (nav_msgs/Odometry) in as PX4 vision odometry
//   (/fmu/in/vehicle_visual_odometry): NED, its north set by initial_heading, timestamp_sample on
//   PX4's clock;
// - the site's global origin to PX4 until it accepts it (without GPS PX4 has none, and its
//   Takeoff mode never ends).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "uav_localization/frames.hpp"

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

    const auto px4_qos = rclcpp::SensorDataQoS().keep_last(100);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("~/imu", rclcpp::SensorDataQoS().keep_last(200));
    imu_sub_ = create_subscription<px4_msgs::msg::SensorCombined>(
      declare_parameter<std::string>("px4.sensor_combined", "/fmu/out/sensor_combined"), px4_qos,
      [this](px4_msgs::msg::SensorCombined::ConstSharedPtr m) {imuCallback(*m);});
    px4_pub_ = create_publisher<px4_msgs::msg::VehicleOdometry>(
      declare_parameter<std::string>("px4.visual_odometry", "/fmu/in/vehicle_visual_odometry"), 10);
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
    Eigen::Vector3d p;
    Eigen::Quaterniond q;
    nwuToNed(odomToNwu(pose, heading_), p, q);

    auto out = std::make_unique<px4_msgs::msg::VehicleOdometry>();
    auto & m = *out;
    m.timestamp = 0;   // set by PX4's bridge on arrival
    m.timestamp_sample = static_cast<uint64_t>(std::max<int64_t>(0, toUs(stamp) + *offset_us_));
    m.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
    m.position = {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
    m.q = {static_cast<float>(q.w()), static_cast<float>(q.x()), static_cast<float>(q.y()),
           static_cast<float>(q.z())};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    m.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
    m.velocity = {nan, nan, nan};
    m.angular_velocity = {nan, nan, nan};
    const float pv = static_cast<float>(position_std_ * position_std_);
    const float ov = static_cast<float>(orientation_std_ * orientation_std_);
    m.position_variance = {pv, pv, pv};
    m.orientation_variance = {ov, ov, ov};
    m.velocity_variance = {nan, nan, nan};
    m.reset_counter = 0;
    m.quality = 0;
    px4_pub_->publish(std::move(out));
    ++sent_;
    age_sum_ += age;
    last_ned_ = p;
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
                "%d IMU samples out, %d poses to PX4 (%.0f ms old on arrival), %d too old; at NED "
                "(%.2f, %.2f, %.2f)", imus_, sent_, sent_ ? 1000.0 * age_sum_ / sent_ : 0.0,
                stale_, last_ned_.x(), last_ned_.y(), last_ned_.z());
    imus_ = sent_ = stale_ = 0;
    age_sum_ = 0.0;
  }

  std::string imu_frame_;
  double heading_, position_std_, orientation_std_, max_age_;
  std::deque<int64_t> offsets_;
  std::optional<int64_t> offset_us_;
  std::optional<rclcpp::Time> last_imu_;
  std::vector<double> global_origin_;
  bool origin_accepted_{false};
  int imus_{0}, sent_{0}, stale_{0};
  double age_sum_{0.0};
  Eigen::Vector3d last_ned_{Eigen::Vector3d::Zero()};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr px4_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp::TimerBase::SharedPtr origin_timer_, report_timer_;
};

}  // namespace uav_localization

RCLCPP_COMPONENTS_REGISTER_NODE(uav_localization::Px4VisionBridge)
