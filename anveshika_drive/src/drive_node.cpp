// Drives the rover from cmd_vel and publishes wheel odometry.
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>

#include "anveshika_drive/kinematics.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace anveshika_drive
{

constexpr std::array<const char *, 4> STEER_JOINTS{
  "left_bogie_front_left_motor_mount_joint",
  "left_bogie_back_left_motor_mount_joint",
  "right_bogie_front_right_motor_mount_joint",
  "right_bogie_back_right_motor_mount_joint"};
constexpr std::array<const char *, 4> DRIVE_JOINTS{
  "front_left_wheel_joint", "back_left_wheel_joint",
  "front_right_wheel_joint", "back_right_wheel_joint"};
constexpr double MAX_MISALIGNMENT = 0.35;  // [rad], wheels do not roll beyond this
constexpr double MIN_SKID_TURN = 0.05;  // [rad/s], in differential mode the wheels slip when
                                        // turning faster
constexpr const char * MODE_NAMES = "ackermann, omni or differential";

/// Positions of the joints, or nothing if the message is about other joints.
std::optional<Eigen::Array4d> positions(
  const sensor_msgs::msg::JointState & msg, const std::array<const char *, 4> & names)
{
  Eigen::Array4d result;
  for (size_t i = 0; i < names.size(); ++i) {
    const auto found = std::find(msg.name.begin(), msg.name.end(), names[i]);
    const size_t index = found - msg.name.begin();
    if (index >= msg.position.size()) {
      return std::nullopt;
    }
    result[i] = msg.position[index];
  }
  return result;
}

class DriveNode : public rclcpp::Node
{
public:
  DriveNode()
  : Node("drive"),
    radius_(declare_parameter("wheel_radius", 0.10)),
    max_wheel_speed_(declare_parameter("max_wheel_speed", 0.5)),
    linear_accel_(declare_parameter("max_linear_accel", 1.0)),
    angular_accel_(declare_parameter("max_angular_accel", 3.0)),
    timeout_(declare_parameter("cmd_vel_timeout", 0.5)),
    odom_frame_(declare_parameter("odom_frame", "odom")),
    base_frame_(declare_parameter("base_frame", "base_footprint")),
    kinematics_(
      declare_parameter("wheelbase", 0.50),
      declare_parameter("track", 0.37),
      declare_parameter("max_ackermann_steer", 45.0) * M_PI / 180,
      declare_parameter("skid_factor", 1.0))
  {
    const auto mode = mode_from_name(declare_parameter("mode", "ackermann"));
    if (!mode) {
      throw std::invalid_argument(std::string("mode must be ") + MODE_NAMES);
    }
    mode_ = requested_mode_ = *mode;

    for (size_t i = 0; i < WHEELS.size(); ++i) {
      const std::string wheel = std::string("drive/") + WHEELS[i];
      steer_publishers_[i] = create_publisher<std_msgs::msg::Float64>(wheel + "/steer", 10);
      speed_publishers_[i] = create_publisher<std_msgs::msg::Float64>(wheel + "/speed", 10);
    }
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    mode_publisher_ = create_publisher<std_msgs::msg::String>(
      "drive_mode/active", rclcpp::QoS(1).transient_local());
    publish_mode();
    if (declare_parameter("publish_tf", true)) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & msg) {on_command(msg);});
    mode_subscription_ = create_subscription<std_msgs::msg::String>(
      "drive_mode", 10, [this](const std_msgs::msg::String & msg) {on_mode(msg);});
    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState & msg) {on_joints(msg);});
  }

private:
  void on_mode(const std_msgs::msg::String & msg)
  {
    if (const auto mode = mode_from_name(msg.data)) {
      requested_mode_ = *mode;
    } else {
      RCLCPP_WARN(
        get_logger(), "Unknown drive mode \"%s\", use %s", msg.data.c_str(), MODE_NAMES);
    }
  }

  void on_command(const geometry_msgs::msg::Twist & msg)
  {
    const Eigen::Vector3d command(msg.linear.x, msg.linear.y, msg.angular.z);
    if (!command.allFinite()) {
      RCLCPP_WARN(get_logger(), "Ignoring cmd_vel that is not finite");
      return;
    }
    command_ = command;
    command_time_ = time_;
  }

  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    const auto steer = positions(msg, STEER_JOINTS);
    const auto rolled = positions(msg, DRIVE_JOINTS);
    if (!steer || !rolled) {
      return;
    }
    const rclcpp::Time now(msg.header.stamp);

    if (time_ && now == *time_) {
      return;
    }
    const bool restarted = !time_ || now < *time_;  // first message, or simulation was reset
    double dt = 0.0;
    if (restarted) {
      pose_.setZero();
      twist_.setZero();
      command_time_.reset();
    } else {
      dt = (now - *time_).seconds();
      const Eigen::Array4d distances =
        (*rolled - rolled_).unaryExpr([](double angle) {return wrap(angle);}) * radius_;
      const Eigen::Vector3d motion =
        kinematics_.body_motion(mode_, (*steer + steer_) / 2, distances);
      pose_ = integrate(pose_, motion);
      publish_odometry(msg.header.stamp, motion / dt);
    }
    steer_ = *steer;
    rolled_ = *rolled;
    time_ = now;
    if (!restarted) {
      control(std::min(dt, 0.1));
    }
  }

  void control(double dt)
  {
    const Eigen::Vector3d target = choose_target();
    const double misaligned = (steer_target_ - steer_).abs().maxCoeff();
    // Hold the wheels back until they point the right way, to avoid scrubbing
    const double readiness = std::max(0.0, 1.0 - misaligned / MAX_MISALIGNMENT);
    if (readiness > 0.0 || is_stopped() || target.isZero(0.0)) {
      Eigen::Vector3d change = target - twist_;
      const double linear = change.head<2>().norm();
      if (linear > linear_accel_ * dt) {
        change.head<2>() *= linear_accel_ * dt / linear;
      }
      change.z() = std::clamp(change.z(), -angular_accel_ * dt, angular_accel_ * dt);
      twist_ = kinematics_.shape(mode_, spin_, twist_ + change);
    }

    const WheelCommands wheels = kinematics_.wheel_commands(mode_, twist_, steer_target_);
    steer_target_ = wheels.angles;
    for (size_t i = 0; i < WHEELS.size(); ++i) {
      std_msgs::msg::Float64 steer, speed;
      steer.data = wheels.angles[i];
      speed.data = readiness * wheels.speeds[i] / radius_;
      steer_publishers_[i]->publish(steer);
      speed_publishers_[i]->publish(speed);
    }
  }

  /// The twist to head for, stopping first if the wheels must be rearranged.
  Eigen::Vector3d choose_target()
  {
    const Eigen::Vector3d stop = Eigen::Vector3d::Zero();
    if (requested_mode_ != mode_) {
      if (!is_stopped()) {
        return stop;
      }
      mode_ = requested_mode_;
      spin_ = false;
      publish_mode();
      RCLCPP_INFO(get_logger(), "Drive mode: %s", to_name(mode_).c_str());
    }

    if (!command_time_ || (*time_ - *command_time_).seconds() > timeout_) {
      return stop;
    }
    const bool spin = kinematics_.is_spin(mode_, command_);
    if (spin != spin_) {
      if (!is_stopped()) {
        return stop;
      }
      spin_ = spin;
    }
    return kinematics_.limit(
      mode_, kinematics_.shape(mode_, spin_, command_), max_wheel_speed_);
  }

  bool is_stopped() const {return twist_.cwiseAbs().maxCoeff() < STOPPED;}

  void publish_mode()
  {
    std_msgs::msg::String msg;
    msg.data = to_name(mode_);
    mode_publisher_->publish(msg);
  }

  void publish_odometry(
    const builtin_interfaces::msg::Time & stamp, const Eigen::Vector3d & velocity)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose_.x();
    odom.pose.pose.position.y = pose_.y();
    odom.pose.pose.orientation.z = std::sin(pose_.z() / 2);
    odom.pose.pose.orientation.w = std::cos(pose_.z() / 2);
    odom.twist.twist.linear.x = velocity.x();
    odom.twist.twist.linear.y = velocity.y();
    odom.twist.twist.angular.z = velocity.z();

    const bool skidding =
      mode_ == Mode::DIFFERENTIAL && std::abs(velocity.z()) > MIN_SKID_TURN;
    const double linear = skidding ? 0.04 : 4e-4;
    const double angular = skidding ? 0.25 : 2.5e-3;
    // Wheels say nothing about z, roll and pitch, so mark those as unknown
    const std::array<double, 6> pose_variance{0.01, 0.01, 1e6, 1e6, 1e6, 0.02};
    const std::array<double, 6> twist_variance{linear, linear, 1e6, 1e6, 1e6, angular};
    for (size_t i = 0; i < 6; ++i) {
      odom.pose.covariance[7 * i] = pose_variance[i];
      odom.twist.covariance[7 * i] = twist_variance[i];
    }
    odom_publisher_->publish(odom);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = pose_.x();
      transform.transform.translation.y = pose_.y();
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  const double radius_, max_wheel_speed_, linear_accel_, angular_accel_, timeout_;
  const std::string odom_frame_, base_frame_;
  const DriveKinematics kinematics_;

  Mode mode_, requested_mode_;
  bool spin_ = false;
  Eigen::Vector3d command_ = Eigen::Vector3d::Zero();
  std::optional<rclcpp::Time> command_time_;
  Eigen::Vector3d twist_ = Eigen::Vector3d::Zero();
  Eigen::Array4d steer_target_ = Eigen::Array4d::Zero();
  Eigen::Vector3d pose_ = Eigen::Vector3d::Zero();

  // Measured. Joint state stamps are also this node's clock, so it works the same on
  // simulated and real time
  Eigen::Array4d steer_, rolled_;
  std::optional<rclcpp::Time> time_;

  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 4> steer_publishers_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 4> speed_publishers_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
};

}  // namespace anveshika_drive

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_drive::DriveNode>());
  rclcpp::shutdown();
}
