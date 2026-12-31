// Simulates the arm's servos: turns the angles for them into joint speeds for Gazebo.
//
// Gazebo has a position controller of its own, but that goes to every new angle at full speed and
// then stops at once. As the angles arrive 50 times a second, this shakes samples out of the claw.
#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

using std_msgs::msg::Float64;

class ArmServos : public rclcpp::Node
{
public:
  ArmServos()
  : Node("arm_servos"),
    gain_(declare_parameter("gain", 10.0)),
    max_speed_(declare_parameter("max_speed", 1.5))
  {
    for (const std::string servo :
      {"base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "claw"})
    {
      // One servo moves both fingers: the right one mimics the left one
      auto & s = servos_["arm_" + (servo == "claw" ? "left_finger" : servo) + "_joint"];
      s.publisher = create_publisher<Float64>("arm/" + servo + "/speed", 10);
      s.subscription = create_subscription<Float64>(
        "arm/" + servo, 10, [&s](const Float64 & msg) {s.target = msg.data;});
    }
    joints_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      [this](const sensor_msgs::msg::JointState & msg) {on_joints(msg);});
  }

private:
  struct Servo
  {
    std::optional<double> target;  // [rad]
    rclcpp::Publisher<Float64>::SharedPtr publisher;
    rclcpp::Subscription<Float64>::SharedPtr subscription;
  };

  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    for (size_t i = 0; i < std::min(msg.name.size(), msg.position.size()); ++i) {
      const auto servo = servos_.find(msg.name[i]);
      if (servo == servos_.end() || !servo->second.target) {
        continue;
      }
      Float64 speed;
      speed.data = std::clamp(
        gain_ * (*servo->second.target - msg.position[i]), -max_speed_, max_speed_);
      servo->second.publisher->publish(speed);
    }
  }

  const double gain_;       // [1/s]
  const double max_speed_;  // [rad/s]
  std::map<std::string, Servo> servos_;  // by joint
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmServos>());
  rclcpp::shutdown();
}
