// Adds BNO055-like orientation error to the simulated body IMU.
//
// Gazebo adds noise to acceleration and angular velocity but always reports a
// perfect orientation. This node perturbs the orientation with an error that
// drifts slowly (first-order Gauss-Markov), as a fusion filter's error does,
// and fills in the covariances.
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>

#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace anveshika_bringup
{

constexpr double DEGREE = M_PI / 180;

/// Roll, pitch and heading error [rad], each Gauss-Markov with a fixed std dev.
class OrientationError
{
public:
  OrientationError(const Eigen::Vector3d & stddev, double correlation_time, uint64_t seed)
  : stddev_(stddev), correlation_time_(correlation_time), random_(seed)
  {
    reset();
  }

  void reset() {value_ = noise();}

  void step(double dt)
  {
    const double decay = std::exp(-dt / correlation_time_);
    value_ = decay * value_ + std::sqrt(1.0 - decay * decay) * noise();
  }

  const Eigen::Vector3d & value() const {return value_;}

private:
  Eigen::Vector3d noise()
  {
    Eigen::Vector3d sample;
    for (double & element : sample) {
      element = normal_(random_);
    }
    return stddev_.cwiseProduct(sample);
  }

  const Eigen::Vector3d stddev_;
  const double correlation_time_;
  std::mt19937_64 random_;
  std::normal_distribution<double> normal_;
  Eigen::Vector3d value_;
};

/// Rotate q by a small rotation vector about the fixed axes, then quantize.
Eigen::Quaterniond apply_error(
  Eigen::Quaterniond q, const Eigen::Vector3d & error, double quaternion_lsb)
{
  const double angle = error.norm();
  if (angle > 0.0) {
    q = Eigen::AngleAxisd(angle, error / angle) * q;
  }
  if (quaternion_lsb > 0.0) {
    q.coeffs() = (q.coeffs() / quaternion_lsb).array().round() * quaternion_lsb;
  }
  return q.normalized();
}

std::array<double, 9> diagonal(const Eigen::Vector3d & stddev)
{
  std::array<double, 9> covariance{};
  for (int i = 0; i < 3; ++i) {
    covariance[4 * i] = stddev[i] * stddev[i];
  }
  return covariance;
}

class ImuOrientationNoise : public rclcpp::Node
{
public:
  ImuOrientationNoise()
  : Node("imu_orientation_noise"),
    quaternion_lsb_(declare_parameter("quaternion_lsb", std::ldexp(1.0, -14)))
  {
    const double heading = declare_parameter("heading_stddev_deg", 2.5) * DEGREE;
    const double tilt = declare_parameter("tilt_stddev_deg", 0.5) * DEGREE;
    const double correlation_time = declare_parameter("correlation_time", 60.0);
    const double accel = declare_parameter("accel_stddev", 0.0116);
    const double gyro = declare_parameter("gyro_stddev", 0.00138);
    const int64_t seed = declare_parameter("seed", -1);  // negative: different every run
    if (correlation_time <= 0.0) {
      throw std::invalid_argument("correlation_time must be positive");
    }

    const Eigen::Vector3d stddev(tilt, tilt, heading);
    error_ = std::make_unique<OrientationError>(
      stddev, correlation_time, seed >= 0 ? seed : std::random_device{}());
    orientation_covariance_ = diagonal(stddev);
    gyro_covariance_ = diagonal(Eigen::Vector3d::Constant(gyro));
    accel_covariance_ = diagonal(Eigen::Vector3d::Constant(accel));

    publisher_ = create_publisher<sensor_msgs::msg::Imu>("imu", 50);
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/sim_raw", 50, [this](sensor_msgs::msg::Imu::UniquePtr msg) {on_imu(*msg);});
  }

private:
  void on_imu(sensor_msgs::msg::Imu & msg)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    if (last_stamp_) {
      if (stamp >= *last_stamp_) {
        error_->step((stamp - *last_stamp_).seconds());
      } else {  // simulation was reset
        error_->reset();
      }
    }
    last_stamp_ = stamp;

    auto & o = msg.orientation;
    const Eigen::Quaterniond q = apply_error(
      Eigen::Quaterniond(o.w, o.x, o.y, o.z), error_->value(), quaternion_lsb_);
    o.w = q.w();
    o.x = q.x();
    o.y = q.y();
    o.z = q.z();
    msg.orientation_covariance = orientation_covariance_;
    msg.angular_velocity_covariance = gyro_covariance_;
    msg.linear_acceleration_covariance = accel_covariance_;
    publisher_->publish(msg);
  }

  const double quaternion_lsb_;
  std::unique_ptr<OrientationError> error_;
  std::array<double, 9> orientation_covariance_, gyro_covariance_, accel_covariance_;
  std::optional<rclcpp::Time> last_stamp_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
};

}  // namespace anveshika_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_bringup::ImuOrientationNoise>());
  rclcpp::shutdown();
}
