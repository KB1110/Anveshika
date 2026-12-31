// Connects ROS to the STM32 that runs the wheels, arm, IMU and batteries. It has the same topics as
// the simulator, so everything else works the same on the real rover.
#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_hardware/protocol.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "serial_port.hpp"
#include "std_msgs/msg/float64.hpp"
#include "stm32_clock.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using sensor_msgs::msg::BatteryState;
using std::chrono_literals::operator""ms;

namespace anveshika_hardware
{

// In the order of protocol.hpp
constexpr std::array<const char *, WHEEL_COUNT> WHEELS{
  "front_left", "back_left", "front_right", "back_right"};
constexpr std::array<const char *, WHEEL_COUNT> STEER_JOINTS{
  "left_bogie_front_left_motor_mount_joint",
  "left_bogie_back_left_motor_mount_joint",
  "right_bogie_front_right_motor_mount_joint",
  "right_bogie_back_right_motor_mount_joint"};
constexpr std::array<const char *, ARM_COUNT> ARM_SERVOS{
  "base", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "claw"};
// One servo moves both fingers: the right one mimics the left one
constexpr std::array<const char *, ARM_COUNT> ARM_JOINTS{
  "arm_base_joint", "arm_shoulder_joint", "arm_elbow_joint", "arm_wrist_roll_joint",
  "arm_wrist_pitch_joint", "arm_left_finger_joint"};
// The rocker arms have no sensors, so show them level
constexpr std::array<const char *, 2> ROCKER_JOINTS{
  "base_left_bogie_joint", "base_right_bogie_joint"};
constexpr double DEGREE = M_PI / 180;
constexpr double COMMAND_LIFETIME = 0.25;  // [s]
constexpr double LINK_TIMEOUT = 0.5;       // [s]
constexpr double RETRY = 1.0;              // between tries to open the port [s]
constexpr double SILENCE = 2.0;            // after which to open the port again [s]
constexpr int WARNING_PERIOD = 5000;       // [ms]
constexpr int IMU_PER_MAG = 5;             // the magnetometer is slower, 20 Hz

class Stm32Node : public rclcpp::Node
{
public:
  Stm32Node()
  : Node("stm32"),
    port_name_(declare_parameter("port", "/dev/ttyTHS1"))
  {
    const auto mounting = declare_parameter("imu_mounting", std::vector<double>{0.0, 0.0, 0.0});
    if (mounting.size() != 3) {
      throw std::invalid_argument("imu_mounting must be [roll, pitch, yaw]");
    }
    imu_to_link_ =
      Eigen::AngleAxisd(mounting[2] * DEGREE, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(mounting[1] * DEGREE, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(mounting[0] * DEGREE, Eigen::Vector3d::UnitX());

    const double heading = declare_parameter("heading_stddev_deg", 2.5) * DEGREE;
    const double tilt = declare_parameter("tilt_stddev_deg", 0.5) * DEGREE;
    const double gyro = declare_parameter("gyro_stddev", 0.00138);
    const double accel = declare_parameter("accel_stddev", 0.0116);
    const double mag = declare_parameter("mag_stddev", 0.6e-6);
    for (int i = 0; i < 3; ++i) {
      imu_msg_.orientation_covariance[4 * i] = i == 2 ? heading * heading : tilt * tilt;
      imu_msg_.angular_velocity_covariance[4 * i] = gyro * gyro;
      imu_msg_.linear_acceleration_covariance[4 * i] = accel * accel;
      mag_msg_.magnetic_field_covariance[4 * i] = mag * mag;
    }
    imu_msg_.header.frame_id = mag_msg_.header.frame_id = "imu_link";

    joint_msg_.name.assign(STEER_JOINTS.begin(), STEER_JOINTS.end());
    for (const std::string wheel : WHEELS) {
      joint_msg_.name.push_back(wheel + "_wheel_joint");
    }
    joint_msg_.name.insert(joint_msg_.name.end(), ARM_JOINTS.begin(), ARM_JOINTS.end());
    joint_msg_.name.insert(joint_msg_.name.end(), ROCKER_JOINTS.begin(), ROCKER_JOINTS.end());
    joint_msg_.position.assign(joint_msg_.name.size(), 0.0);
    joint_msg_.velocity.assign(joint_msg_.name.size(), 0.0);
    joint_msg_.effort.assign(joint_msg_.name.size(), 0.0);

    joint_publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>("imu", 50);
    mag_publisher_ = create_publisher<sensor_msgs::msg::MagneticField>("imu/mag", 10);
    battery_publishers_ = {
      create_publisher<BatteryState>("battery_1", 10),
      create_publisher<BatteryState>("battery_2", 10)};
    diagnostics_publisher_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    for (int i = 0; i < WHEEL_COUNT; ++i) {
      const std::string wheel = std::string("drive/") + WHEELS[i];
      subscribe(wheel + "/speed", wheels_, i, command_.speed[i]);
      subscribe(wheel + "/steer", wheels_, WHEEL_COUNT + i, command_.steer[i]);
    }
    for (int i = 0; i < ARM_COUNT; ++i) {
      subscribe(std::string("arm/") + ARM_SERVOS[i], arm_, i, arm_command_.angle[i]);
    }
    read_timer_ = create_wall_timer(5ms, [this] {read();});
    send_timer_ = create_wall_timer(10ms, [this] {send();});
    diagnostics_timer_ = create_wall_timer(1000ms, [this] {publish_diagnostics();});
  }

private:
  /// Topics that make up one message for the STM32.
  template<size_t COUNT>
  struct Inputs
  {
    std::array<std::optional<rclcpp::Time>, COUNT> received;
    std::array<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr, COUNT> subscriptions;
    bool changed = false;
  };

  template<size_t COUNT>
  void subscribe(const std::string & topic, Inputs<COUNT> & inputs, int index, float & value)
  {
    inputs.subscriptions[index] = create_subscription<std_msgs::msg::Float64>(
      topic, 10, [this, &inputs, index, &value](const std_msgs::msg::Float64 & msg) {
        value = msg.data;
        inputs.received[index] = steady_.now();
        inputs.changed = true;
      });
  }

  void send()
  {
    send(wheels_, command_);
    send(arm_, arm_command_);
  }

  /// Pass the latest commands on. If any of them stops coming, the STM32 gets nothing either,
  /// and stops the wheels, or holds the arm still.
  template<size_t COUNT, typename Message>
  void send(Inputs<COUNT> & inputs, const Message & message)
  {
    if (!inputs.changed || !port_.is_open()) {
      return;
    }
    for (const auto & time : inputs.received) {
      if (!time || (steady_.now() - *time).seconds() > COMMAND_LIFETIME) {
        return;
      }
    }
    inputs.changed = false;
    uint8_t frame[MAX_FRAME];
    const size_t size = write_frame(message, frame);
    if (!port_.write(frame, size)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_, WARNING_PERIOD, "Could not send a command to the STM32");
    }
  }

  void read()
  {
    if (!port_.is_open() && !connect()) {
      return;
    }
    std::array<uint8_t, 1024> data;
    const size_t count = port_.read(data.data(), data.size());
    for (size_t i = 0; i < count; ++i) {
      if (!reader_.read(data[i])) {
        continue;
      }
      State state;
      Imu imu;
      Batteries batteries;
      if (reader_.get(state)) {
        on_state(state);
      } else if (reader_.get(imu)) {
        on_imu(imu);
      } else if (reader_.get(batteries)) {
        on_batteries(batteries);
      } else {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), steady_, WARNING_PERIOD,
          "The STM32 sent an unknown message. Is its firmware from this version of the repo?");
      }
    }
    if (!is_linked() && (steady_.now() - *tried_).seconds() > SILENCE) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_, WARNING_PERIOD,
        "Nothing from the STM32 on %s. Check its power, and that TX and RX are crossed",
        port_name_.c_str());
      // An unplugged USB adapter just stays silent, so open the port again
      port_.close();
    }
  }

  bool connect()
  {
    if (tried_ && (steady_.now() - *tried_).seconds() < RETRY) {
      return false;
    }
    tried_ = steady_.now();
    if (!port_.open(port_name_)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), steady_, WARNING_PERIOD, "Cannot open %s: %s",
        port_name_.c_str(), std::strerror(errno));
      return false;
    }
    return true;
  }

  bool is_linked()
  {
    return state_time_ && (steady_.now() - *state_time_).seconds() < LINK_TIMEOUT;
  }

  /// A message's time in ROS time, or nothing if it is not after the last one.
  std::optional<rclcpp::Time> stamp(uint32_t time, std::optional<rclcpp::Time> & last)
  {
    const rclcpp::Time stamp(clock_.update(time, now().nanoseconds()), RCL_ROS_TIME);
    if (clock_.restarted()) {
      rolled_.reset();
    }
    // Far before it is fine: then ROS time was set back
    if (last && stamp <= *last && (*last - stamp).seconds() < 0.5) {
      return std::nullopt;
    }
    last = stamp;
    return stamp;
  }

  void on_state(const State & state)
  {
    if (!is_linked()) {
      RCLCPP_INFO(get_logger(), "Connected to the STM32 on %s", port_name_.c_str());
    }
    state_time_ = steady_.now();
    report(state.flags);
    flags_ = state.flags;
    const auto time = stamp(state.time, last_state_);
    if (!time) {
      return;
    }
    for (int i = 0; i < WHEEL_COUNT; ++i) {
      joint_msg_.position[i] = state.steer[i];
      // Add up the changes, as the STM32's own count starts again when it restarts
      if (rolled_) {
        const auto change = static_cast<int32_t>(
          static_cast<uint32_t>(state.rolled[i]) - static_cast<uint32_t>((*rolled_)[i]));
        joint_msg_.position[WHEEL_COUNT + i] += change * static_cast<double>(ROLLED_UNIT);
      }
      joint_msg_.velocity[WHEEL_COUNT + i] = state.speed[i];
      // The torque is not known, so this is the throttle, -1 to 1. Useful for tuning
      joint_msg_.effort[WHEEL_COUNT + i] = state.throttle[i];
    }
    for (int i = 0; i < ARM_COUNT; ++i) {
      joint_msg_.position[2 * WHEEL_COUNT + i] = state.arm[i];
    }
    rolled_.emplace();
    std::copy(std::begin(state.rolled), std::end(state.rolled), rolled_->begin());
    joint_msg_.header.stamp = *time;
    joint_publisher_->publish(joint_msg_);
  }

  void on_imu(const Imu & imu)
  {
    calibration_ = imu.calibration;
    const auto time = stamp(imu.time, last_imu_);
    Eigen::Quaterniond orientation(
      imu.quaternion[0], imu.quaternion[1], imu.quaternion[2], imu.quaternion[3]);
    // All zeros while the chip is starting
    if (!time || std::abs(orientation.norm() * Imu::QUATERNION_UNIT - 1.0) > 0.1) {
      return;
    }
    orientation = orientation.normalized() * imu_to_link_.inverse();
    imu_msg_.header.stamp = *time;
    imu_msg_.orientation.w = orientation.w();
    imu_msg_.orientation.x = orientation.x();
    imu_msg_.orientation.y = orientation.y();
    imu_msg_.orientation.z = orientation.z();
    fill(imu_msg_.angular_velocity, imu.gyro, Imu::GYRO_UNIT);
    fill(imu_msg_.linear_acceleration, imu.accel, Imu::ACCEL_UNIT);
    imu_publisher_->publish(imu_msg_);

    if (++imu_count_ % IMU_PER_MAG == 0) {
      mag_msg_.header.stamp = *time;
      fill(mag_msg_.magnetic_field, imu.mag, Imu::MAG_UNIT);
      mag_publisher_->publish(mag_msg_);
    }
  }

  /// Convert a reading to SI units and to the axes of imu_link.
  template<typename Vector>
  void fill(Vector & result, const int16_t (& reading)[3], double unit) const
  {
    const Eigen::Vector3d value =
      imu_to_link_ * (unit * Eigen::Vector3d(reading[0], reading[1], reading[2]));
    result.x = value.x();
    result.y = value.y();
    result.z = value.z();
  }

  void on_batteries(const Batteries & batteries)
  {
    batteries_ = batteries;
    for (int i = 0; i < 2; ++i) {
      constexpr float UNKNOWN = std::numeric_limits<float>::quiet_NaN();
      const bool in_use = batteries.in_use == i;
      BatteryState msg;
      msg.header.stamp = now();
      msg.voltage = batteries.voltage[i];
      msg.percentage = batteries.level[i];
      msg.current = in_use ? -batteries.current : 0.0f;  // negative when discharging
      msg.temperature = msg.charge = msg.capacity = msg.design_capacity = UNKNOWN;
      msg.power_supply_status = in_use ?
        BatteryState::POWER_SUPPLY_STATUS_DISCHARGING :
        BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
      msg.present = batteries.voltage[i] > 1.0f;
      msg.location = "battery " + std::to_string(i + 1);
      battery_publishers_[i]->publish(msg);

      const bool swap = batteries.swap >> i & 1;
      if (swap && !swap_[i]) {
        RCLCPP_WARN(
          get_logger(), "Swap battery %d: %.1f V, %.0f%%%s", i + 1, batteries.voltage[i],
          100 * batteries.level[i], in_use ? ", in use" : "");
      }
      swap_[i] = swap;
    }
  }

  /// Log what went wrong, or right again.
  void report(uint8_t flags)
  {
    const auto began = [&](uint8_t flag) {return (flags & flag) && !(flags_ & flag);};
    const auto ended = [&](uint8_t flag) {return !(flags & flag) && (flags_ & flag);};
    if (began(State::STALLED)) {
      RCLCPP_ERROR(
        get_logger(), "Stopped: a wheel did not turn at high throttle. It is blocked, or its "
        "encoder is broken. Stop or reverse to try again");
    }
    if (began(State::NO_MOTOR_DRIVER)) {
      RCLCPP_ERROR(get_logger(), "The STM32 gets no answer from the PWM driver");
    } else if (ended(State::NO_MOTOR_DRIVER)) {
      RCLCPP_INFO(get_logger(), "The PWM driver answers again");
    }
    if (began(State::NO_IMU)) {
      RCLCPP_ERROR(get_logger(), "The STM32 gets no answer from the IMU");
    } else if (ended(State::NO_IMU)) {
      RCLCPP_INFO(get_logger(), "The IMU answers again");
    }
  }

  void publish_diagnostics()
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    const auto add = [&](const std::string & name, bool ok, const std::string & message)
      -> DiagnosticStatus & {
        auto & status = array.status.emplace_back();
        status.name = "rover: " + name;
        status.hardware_id = "stm32";
        status.level = ok ? DiagnosticStatus::OK : DiagnosticStatus::ERROR;
        status.message = message;
        return status;
      };
    const auto value = [](DiagnosticStatus & status, const std::string & key, auto number) {
        auto & entry = status.values.emplace_back();
        entry.key = key;
        entry.value = std::to_string(number);
      };

    const bool linked = is_linked();
    value(
      add("STM32", linked, linked ? "connected" : "no messages"),
      "damaged messages", reader_.damaged());
    if (linked) {
      const bool stalled = flags_ & State::STALLED, no_driver = flags_ & State::NO_MOTOR_DRIVER;
      add(
        "motors", !stalled && !no_driver, no_driver ? "PWM driver does not answer" :
        stalled ? "stopped, a wheel is blocked" :
        flags_ & State::NO_COMMAND ? "stopped, no commands" : "running");
      add("arm", !no_driver, flags_ & State::ARM_OFF ? "off, no commands yet" : "on");
      const bool imu_ok = !(flags_ & State::NO_IMU);
      auto & imu = add("IMU", imu_ok, imu_ok ? "running" : "does not answer");
      if (calibration_) {  // 0 to 3 each
        value(imu, "calibration: heading", *calibration_ >> 6 & 3);
        value(imu, "calibration: gyro", *calibration_ >> 4 & 3);
        value(imu, "calibration: accelerometer", *calibration_ >> 2 & 3);
        value(imu, "calibration: magnetometer", *calibration_ & 3);
      }
    }
    if (linked && batteries_) {
      for (int i = 0; i < 2; ++i) {
        const bool in_use = batteries_->in_use == i;
        auto & battery = add(
          "battery " + std::to_string(i + 1), true,
          std::string(in_use ? "in use" : "not in use") + (swap_[i] ? ", swap it" : ""));
        if (swap_[i]) {
          battery.level = DiagnosticStatus::WARN;
        }
        value(battery, "voltage", batteries_->voltage[i]);
        value(battery, "level", batteries_->level[i]);
        if (in_use) {
          value(battery, "current", batteries_->current);
        }
      }
    }
    diagnostics_publisher_->publish(array);
  }

  const std::string port_name_;
  Eigen::Quaterniond imu_to_link_;
  SerialPort port_;
  FrameReader reader_;
  Stm32Clock clock_;
  // For timeouts, as ROS time can be set to another time while running
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  std::optional<rclcpp::Time> tried_, state_time_;  // last try to open the port, last state

  Command command_{};
  ArmCommand arm_command_{};
  Inputs<2 * WHEEL_COUNT> wheels_;
  Inputs<ARM_COUNT> arm_;

  uint8_t flags_ = 0;
  std::optional<uint8_t> calibration_;
  std::optional<Batteries> batteries_;
  std::array<bool, 2> swap_{};
  std::optional<std::array<int32_t, WHEEL_COUNT>> rolled_;
  std::optional<rclcpp::Time> last_state_, last_imu_;
  int imu_count_ = 0;

  sensor_msgs::msg::JointState joint_msg_;
  sensor_msgs::msg::Imu imu_msg_;
  sensor_msgs::msg::MagneticField mag_msg_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_publisher_;
  std::array<rclcpp::Publisher<BatteryState>::SharedPtr, 2> battery_publishers_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr read_timer_, send_timer_, diagnostics_timer_;
};

}  // namespace anveshika_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_hardware::Stm32Node>());
  rclcpp::shutdown();
}
