// Corrects the wheels' odometry when they slip.
//
// The odometry filter cannot do this: the wheels report more often than the camera and with
// less noise, so it believes them when the two disagree. SLAM then follows the wheels while the
// rover stands still.
//
// Publishes the corrected odometry, of which only the speed counts, and wheel_grip: the part of
// the wheels' speed that moves the rover.
#include <memory>

#include "grip_estimator.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace anveshika_slam
{

class WheelSlip : public rclcpp::Node
{
public:
  WheelSlip()
  : Node("wheel_slip")
  {
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom/corrected", 10);
    grip_publisher_ = create_publisher<std_msgs::msg::Float64>("wheel_grip", 10);
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10, [this](const nav_msgs::msg::Odometry & msg) {on_wheels(msg);});
    camera_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "visual_odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        estimator_.add_camera(time(msg), speed(msg));
      });
  }

private:
  static double time(const nav_msgs::msg::Odometry & msg)
  {
    return rclcpp::Time(msg.header.stamp).seconds();
  }

  static Eigen::Vector2d speed(const nav_msgs::msg::Odometry & msg)
  {
    return {msg.twist.twist.linear.x, msg.twist.twist.linear.y};
  }

  void on_wheels(nav_msgs::msg::Odometry msg)
  {
    estimator_.add_wheels(time(msg), speed(msg));
    std_msgs::msg::Float64 grip;
    grip.data = estimator_.grip();
    msg.twist.twist.linear.x *= grip.data;
    msg.twist.twist.linear.y *= grip.data;
    odom_publisher_->publish(msg);
    grip_publisher_->publish(grip);
  }

  GripEstimator estimator_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr grip_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr camera_subscription_;
};

}  // namespace anveshika_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_slam::WheelSlip>());
  rclcpp::shutdown();
}
