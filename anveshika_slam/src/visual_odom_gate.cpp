// Drops visual odometry that claims the rover moved faster than it can.
//
// Tracking sometimes jumps, for example while climbing out of a ditch. The odometry filter
// can reject outliers too, but only compared with its own estimate: once a jump has got in,
// it would reject the correct measurements that follow.
#include <cmath>
#include <memory>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace anveshika_slam
{

class VisualOdomGate : public rclcpp::Node
{
public:
  VisualOdomGate()
  : Node("visual_odom_gate"), max_speed_(declare_parameter("max_speed", 0.28))
  {
    publisher_ = create_publisher<nav_msgs::msg::Odometry>("visual_odom", 10);
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "visual_odom/raw", 10, [this](const nav_msgs::msg::Odometry & msg) {on_odom(msg);});
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    const auto & v = msg.twist.twist.linear;
    const double speed = std::hypot(v.x, v.y, v.z);
    if (speed <= max_speed_) {  // also false for NaN
      publisher_->publish(msg);
    } else {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "Ignoring a jump in visual odometry (%.1f m/s)", speed);
    }
  }

  const double max_speed_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

}  // namespace anveshika_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_slam::VisualOdomGate>());
  rclcpp::shutdown();
}
