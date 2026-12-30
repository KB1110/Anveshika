// Marks steep slopes and ditches from the depth camera, in the SLAM map.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_terrain/terrain_grid.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace anveshika_terrain
{

constexpr double MAX_WAIT = 1.0;  // [s], for the pose that belongs to an image
constexpr size_t MAX_WAITING = 20;  // images
constexpr double STANDING_RADIUS = 0.35;  // [m], the ground under the rover

/// Green (easy) through yellow to red, and purple for no-go.
uint32_t colour(int8_t cost)
{
  if (cost == NO_GO) {
    return 0xC000FF;
  }
  const double part = std::clamp(cost / 99.0, 0.0, 1.0);
  const auto red = static_cast<uint32_t>(std::min(2 * part, 1.0) * 255);
  const auto green = static_cast<uint32_t>(std::min(2 - 2 * part, 1.0) * 200);
  return red << 16 | green << 8;
}

class TerrainNode : public rclcpp::Node
{
public:
  TerrainNode()
  : Node("terrain"),
    map_frame_(declare_parameter("map_frame", "map")),
    base_frame_(declare_parameter("base_frame", "base_footprint")),
    grid_(declare_settings()),
    tf_(get_clock(), std::chrono::seconds(5)),
    tf_listener_(tf_)
  {
    for (double x = -STANDING_RADIUS; x <= STANDING_RADIUS; x += 0.05) {
      for (double y = -STANDING_RADIUS; y <= STANDING_RADIUS; y += 0.05) {
        if (std::hypot(x, y) < STANDING_RADIUS) {
          standing_.emplace_back(x, y, 0.0);
        }
      }
    }

    const auto latched = rclcpp::QoS(1).transient_local();
    cost_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("terrain/cost", latched);
    slope_publisher_ = create_publisher<sensor_msgs::msg::Image>("terrain/slope", latched);
    cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("terrain/cloud", latched);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "depth/points_ordered", 5,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
        waiting_.push_back(cloud);
        if (waiting_.size() > MAX_WAITING) {
          waiting_.pop_front();
        }
      });
    image_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() {add_images();});
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / declare_parameter("publish_rate", 2.0)),
      [this]() {publish();});
  }

private:
  TerrainSettings declare_settings()
  {
    TerrainSettings s;
    s.size = declare_parameter("size", s.size);
    s.resolution = declare_parameter("resolution", s.resolution);
    s.free_slope = declare_parameter("free_slope", s.free_slope);
    s.max_slope = declare_parameter("max_slope", s.max_slope);
    s.slope_radius = declare_parameter("slope_radius", s.slope_radius);
    s.detail_radius = declare_parameter("detail_radius", s.detail_radius);
    s.max_detail_slope = declare_parameter("max_detail_slope", s.max_detail_slope);
    s.min_drop = declare_parameter("min_drop", s.min_drop);
    s.wall_distance = declare_parameter("wall_distance", s.wall_distance);
    s.hidden_cost = static_cast<int>(declare_parameter("hidden_cost", s.hidden_cost));
    return s;
  }

  /// Add the images whose pose is known by now. SLAM publishes it a little later.
  void add_images()
  {
    while (!waiting_.empty()) {
      const auto cloud = waiting_.front();
      const rclcpp::Time stamp(cloud->header.stamp);
      try {
        const Eigen::Isometry3d camera = tf2::transformToEigen(
          tf_.lookupTransform(map_frame_, cloud->header.frame_id, stamp));
        const Eigen::Isometry3d base = tf2::transformToEigen(
          tf_.lookupTransform(map_frame_, base_frame_, stamp));
        add_image(*cloud, camera, base);
        skipped_ = 0;
      } catch (const tf2::TransformException & error) {
        const rclcpp::Time newest(waiting_.back()->header.stamp);
        if ((newest - stamp).seconds() < MAX_WAIT) {
          return;
        }
        if (++skipped_ >= 10) {  // a few are normal while SLAM starts
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "No pose for the depth images: %s", error.what());
        }
      }
      waiting_.pop_front();
    }
  }

  void add_image(
    const sensor_msgs::msg::PointCloud2 & cloud, const Eigen::Isometry3d & camera,
    const Eigen::Isometry3d & base)
  {
    DepthImage image;
    image.rows = cloud.height;
    image.columns = cloud.width;
    image.camera = camera.translation();
    image.points.reserve(image.rows * image.columns);
    image.hit.reserve(image.rows * image.columns);
    sensor_msgs::PointCloud2ConstIterator<float> xyz(cloud, "x"), hit(cloud, "hit");
    for (; xyz != xyz.end(); ++xyz, ++hit) {
      image.points.push_back(camera * Eigen::Vector3d(xyz[0], xyz[1], xyz[2]));
      image.hit.push_back(*hit > 0.5f);
    }

    std::vector<Eigen::Vector3d> standing;
    for (const Eigen::Vector3d & point : standing_) {
      standing.push_back(base * point);
    }
    grid_.move_to(base.translation().x(), base.translation().y());
    grid_.add_standing_ground(standing);
    grid_.add_image(image);
    new_stamp_ = cloud.header.stamp;
  }

  void publish()
  {
    if (!new_stamp_) {
      return;
    }
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = *new_stamp_;
    msg.header.frame_id = map_frame_;
    msg.info.map_load_time = *new_stamp_;
    msg.info.resolution = grid_.resolution();
    msg.info.width = msg.info.height = grid_.width();
    msg.info.origin.position.x = grid_.origin().x();
    msg.info.origin.position.y = grid_.origin().y();
    msg.data = grid_.cost();
    new_stamp_.reset();
    if (cloud_publisher_->get_subscription_count() > 0) {
      publish_cloud(msg);
    }
    publish_slope(msg);
    cost_publisher_->publish(msg);
  }

  /// Rise per metre along x and y for each cell of the cost map, as a two-channel image.
  void publish_slope(const nav_msgs::msg::OccupancyGrid & map)
  {
    std::vector<Eigen::Vector2f> slopes;
    slopes.reserve(map.data.size());
    for (size_t cell = 0; cell < map.data.size(); ++cell) {
      slopes.push_back(grid_.gradient(cell).cast<float>());
    }
    sensor_msgs::msg::Image image;
    image.header = map.header;
    image.width = map.info.width;
    image.height = map.info.height;
    image.encoding = "32FC2";
    image.step = image.width * sizeof(Eigen::Vector2f);
    image.data.resize(image.step * image.height);
    std::memcpy(image.data.data(), slopes.data(), image.data.size());
    slope_publisher_->publish(image);
  }

  /// Show the cost on the ground's surface, for RViz.
  void publish_cloud(const nav_msgs::msg::OccupancyGrid & map)
  {
    using sensor_msgs::msg::PointField;
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = map.header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32,
      "z", 1, PointField::FLOAT32, "rgb", 1, PointField::UINT32);
    modifier.resize(
      std::count_if(map.data.begin(), map.data.end(), [](int8_t cost) {return cost >= 0;}));
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
    sensor_msgs::PointCloud2Iterator<uint32_t> rgb(cloud, "rgb");
    for (size_t cell = 0; cell < map.data.size(); ++cell) {
      if (map.data[cell] >= 0) {
        const Eigen::Vector3f point = grid_.surface(cell).cast<float>();
        std::copy(point.begin(), point.end(), &xyz[0]);
        *rgb = colour(map.data[cell]);
        ++xyz;
        ++rgb;
      }
    }
    cloud_publisher_->publish(cloud);
  }

  const std::string map_frame_, base_frame_;
  TerrainGrid grid_;
  std::vector<Eigen::Vector3d> standing_;  // points under the rover, in its own frame
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> waiting_;
  int skipped_ = 0;
  std::optional<builtin_interfaces::msg::Time> new_stamp_;  // of data not published yet

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr cost_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr slope_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr image_timer_, publish_timer_;
};

}  // namespace anveshika_terrain

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_terrain::TerrainNode>());
  rclcpp::shutdown();
}
