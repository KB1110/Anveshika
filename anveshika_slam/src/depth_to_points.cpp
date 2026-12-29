// Turns depth images into small, clean point clouds for 3D SLAM.
//
// Each block of pixels becomes one point at the block's median depth, which averages
// out most of the sensor noise. Blocks that straddle an edge are dropped.
//
// depth/points_ordered has the same points for the terrain detector, which also needs to know
// where the camera saw nothing: it keeps the image's rows and columns.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace anveshika_slam
{

constexpr float NOTHING = std::numeric_limits<float>::infinity();
constexpr float UNUSABLE = std::numeric_limits<float>::quiet_NaN();

class DepthToPoints : public rclcpp::Node
{
public:
  DepthToPoints()
  : Node("depth_to_points"),
    block_(declare_parameter("block_size", 8)),
    min_depth_(declare_parameter("min_depth", 0.3)),
    max_depth_(declare_parameter("max_depth", 5.0)),
    max_spread_(declare_parameter("max_spread", 0.3)),
    period_(1.0 / declare_parameter("rate", 10.0))
  {
    publisher_ = create_publisher<PointCloud2>("depth/points", 10);
    ordered_publisher_ = create_publisher<PointCloud2>("depth/points_ordered", 2);
    info_subscription_ = create_subscription<CameraInfo>(
      "camera_info", rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr msg) {info_ = msg;});
    // Reliable: images are sent in many pieces, and losing one piece loses the image
    image_subscription_ = create_subscription<Image>(
      "depth_image", 2, [this](const Image & msg) {on_image(msg);});
  }

private:
  void on_image(const Image & msg)
  {
    const rclcpp::Time now(msg.header.stamp);
    if (!info_) {
      return;
    }
    if (last_) {
      const double passed = (now - *last_).seconds();
      // Allow half a frame of slack so 30 Hz input gives an even 10 Hz
      if (passed >= 0.0 && passed < period_ - 0.017) {
        return;
      }
    }
    last_ = now;

    std::vector<float> depths;
    if (msg.encoding == "32FC1") {
      depths = block_depths<float>(msg, 1.0f);
    } else if (msg.encoding == "16UC1" || msg.encoding == "mono16") {
      depths = block_depths<uint16_t>(msg, 1e-3f);  // millimetres, from the real camera
    } else {
      RCLCPP_ERROR_ONCE(
        get_logger(), "Unsupported depth encoding %s", msg.encoding.c_str());
      return;
    }
    const uint32_t rows = msg.height / block_, columns = msg.width / block_;
    publish_points(msg.header, depths, columns);
    if (ordered_publisher_->get_subscription_count() > 0) {
      publish_ordered(msg.header, depths, rows, columns);
    }
  }

  /// Median depth [m] of each square of pixels: infinite if out of range, NaN if unusable.
  template<typename Pixel>
  std::vector<float> block_depths(const Image & msg, float scale) const
  {
    std::vector<float> depths, pixels(block_ * block_);
    for (uint32_t top = 0; top + block_ <= msg.height; top += block_) {
      for (uint32_t left = 0; left + block_ <= msg.width; left += block_) {
        auto pixel = pixels.begin();
        for (uint32_t row = top; row < top + block_; ++row) {
          const auto * line = reinterpret_cast<const Pixel *>(&msg.data[row * msg.step]);
          for (uint32_t column = left; column < left + block_; ++column) {
            const float depth = line[column] * scale;
            // Also false for NaN
            *pixel++ = depth > min_depth_ ? depth : NOTHING;
          }
        }
        std::sort(pixels.begin(), pixels.end());
        const size_t count = pixels.size();
        const float spread = pixels[3 * count / 4] - pixels[count / 4];
        // Invalid pixels are infinite and sort last, so they fail this test too
        depths.push_back(spread < max_spread_ ? pixels[count / 2] : UNUSABLE);
      }
    }
    return depths;
  }

  /// Write the point (x right, y down, z forward) that a block sees at this depth.
  void back_project(
    uint32_t row, uint32_t column, float depth,
    sensor_msgs::PointCloud2Iterator<float> & point) const
  {
    const auto & k = info_->k;
    const double u = (column + 0.5) * block_ - 0.5, v = (row + 0.5) * block_ - 0.5;
    point[0] = (u - k[2]) / k[0] * depth;
    point[1] = (v - k[5]) / k[4] * depth;
    point[2] = depth;
  }

  void publish_points(
    const std_msgs::msg::Header & header, const std::vector<float> & depths, uint32_t columns)
  {
    PointCloud2 cloud;
    cloud.header = header;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      3, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32);
    const auto in_range = [this](float depth) {return depth < max_depth_;};
    modifier.resize(std::count_if(depths.begin(), depths.end(), in_range));
    sensor_msgs::PointCloud2Iterator<float> point(cloud, "x");
    for (size_t i = 0; i < depths.size(); ++i) {
      if (in_range(depths[i])) {
        back_project(i / columns, i % columns, depths[i], point);
        ++point;
      }
    }
    publisher_->publish(cloud);
  }

  void publish_ordered(
    const std_msgs::msg::Header & header, const std::vector<float> & depths, uint32_t rows,
    uint32_t columns)
  {
    PointCloud2 cloud;
    cloud.header = header;
    cloud.is_dense = false;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32,
      "hit", 1, PointField::FLOAT32);
    modifier.resize(columns, rows);
    cloud.row_step = columns * cloud.point_step;  // resize() leaves this wrong
    sensor_msgs::PointCloud2Iterator<float> point(cloud, "x");
    for (size_t i = 0; i < depths.size(); ++i, ++point) {
      // Rays that reach nothing in range end at max_depth, with hit = 0
      const float depth = depths[i] >= max_depth_ ? max_depth_ : depths[i];
      back_project(i / columns, i % columns, depth, point);
      point[3] = depths[i] < max_depth_;
    }
    ordered_publisher_->publish(cloud);
  }

  const uint32_t block_;
  const float min_depth_, max_depth_, max_spread_;
  const double period_;
  CameraInfo::ConstSharedPtr info_;
  std::optional<rclcpp::Time> last_;
  rclcpp::Publisher<PointCloud2>::SharedPtr publisher_, ordered_publisher_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<Image>::SharedPtr image_subscription_;
};

}  // namespace anveshika_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_slam::DepthToPoints>());
  rclcpp::shutdown();
}
