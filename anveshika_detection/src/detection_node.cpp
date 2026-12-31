// Finds the red samples and the blue container in the camera's pictures.
//
// Publishes, in the rover's frame at the time of the picture:
//   detection/sample     a message for each sample
//   detection/container  the container
//   detection/image      the picture with both marked, while something subscribes to it
#include <algorithm>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>

#include "anveshika_detection/detector.hpp"
#include "anveshika_interfaces/msg/cylinder.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace anveshika_detection
{

using sensor_msgs::msg::Image;
using CylinderMsg = anveshika_interfaces::msg::Cylinder;

class DetectionNode : public rclcpp::Node
{
public:
  DetectionNode()
  : Node("detection"),
    period_(1.0 / declare_parameter("rate", 5.0)),
    width_(declare_parameter("width", 640)),
    detector_(read_settings()),
    synchronizer_(Policy(10), colour_subscription_, depth_subscription_),
    tf_(get_clock()),
    tf_listener_(tf_)
  {
    sample_publisher_ = create_publisher<CylinderMsg>("detection/sample", 10);
    container_publisher_ = create_publisher<CylinderMsg>("detection/container", 10);
    image_publisher_ = create_publisher<Image>("detection/image", 1);
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo & msg) {info_ = msg;});
    colour_subscription_.subscribe(this, "image", rmw_qos_profile_default);
    depth_subscription_.subscribe(this, "aligned_depth", rmw_qos_profile_default);
    synchronizer_.registerCallback(
      std::bind(
        &DetectionNode::on_images, this, std::placeholders::_1, std::placeholders::_2));
  }

private:
  DetectorSettings read_settings()
  {
    DetectorSettings s;
    const auto colour = [this](const std::string & name, const Colour & c) -> Colour {
        const auto v = declare_parameter(
          name, std::vector<int64_t>{c.from_hue, c.to_hue, c.min_saturation, c.min_value});
        if (v.size() != 4) {
          throw std::invalid_argument(name + " needs 4 numbers");
        }
        return {static_cast<int>(v[0]), static_cast<int>(v[1]), static_cast<int>(v[2]),
          static_cast<int>(v[3])};
      };
    s.sample_colour = colour("sample_colour", s.sample_colour);
    s.container_colour = colour("container_colour", s.container_colour);
    s.sample_diameter = declare_parameter("sample_diameter", s.sample_diameter);
    s.sample_length = declare_parameter("sample_length", s.sample_length);
    s.container_diameter = declare_parameter("container_diameter", s.container_diameter);
    s.container_height = declare_parameter("container_height", s.container_height);
    s.tolerance = declare_parameter("tolerance", s.tolerance);
    return s;
  }

  void on_images(const Image::ConstSharedPtr & colour, const Image::ConstSharedPtr & depth)
  {
    const rclcpp::Time now(colour->header.stamp);
    if (last_ && now >= *last_ && (now - *last_).seconds() < period_ - 0.017) {
      return;
    }
    if (!info_ || colour->width != depth->width || colour->height != depth->height) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for a camera_info, and a depth image that is aligned to the colour image");
      return;
    }
    last_ = now;

    Picture picture;
    try {
      picture.camera =
        tf2::transformToEigen(
        tf_.lookupTransform("base_footprint", colour->header.frame_id, tf2::TimePointZero));
      picture.colour = cv_bridge::toCvShare(colour, sensor_msgs::image_encodings::BGR8)->image;
      if (depth->encoding == "32FC1") {
        picture.depth = cv_bridge::toCvShare(depth)->image;
      } else {  // millimetres, from the real camera
        cv_bridge::toCvShare(depth, "16UC1")->image.convertTo(picture.depth, CV_32F, 1e-3);
      }
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
      return;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
      return;
    }
    // The camera info may be for another size of the same picture
    const double scale = static_cast<double>(colour->width) / info_->width;
    picture.focal_x = info_->k[0] * scale;
    picture.focal_y = info_->k[4] * scale;
    picture.centre_x = info_->k[2] * scale;
    picture.centre_y = info_->k[5] * scale;
    picture = picture.shrink(std::max<int>(1, colour->width / width_));

    const auto container = detector_.container(picture);
    auto samples = detector_.samples(picture);
    // Not those that are already in the container
    samples.erase(
      std::remove_if(
        samples.begin(), samples.end(), [&](const Cylinder & sample) {
          return container && (sample.centre - container->centre).head<2>().norm() <
          container->diameter / 2 && sample.centre.z() < container->centre.z() + container->length;
        }), samples.end());
    for (const auto & sample : samples) {
      sample_publisher_->publish(to_message(sample, colour->header.stamp));
    }
    if (container) {
      container_publisher_->publish(to_message(*container, colour->header.stamp));
    }

    if (image_publisher_->get_subscription_count() > 0) {
      for (const auto & sample : samples) {
        mark(picture.colour, sample, "sample");
      }
      if (container) {
        mark(picture.colour, *container, "container");
      }
      image_publisher_->publish(
        *cv_bridge::CvImage(colour->header, "bgr8", picture.colour).toImageMsg());
    }
  }

  static CylinderMsg to_message(const Cylinder & cylinder, const rclcpp::Time & stamp)
  {
    CylinderMsg msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_footprint";
    msg.pose.position = tf2::toMsg(cylinder.centre);
    // The shortest turn from z to the axis, which does not point down
    const Eigen::Vector3d & axis = cylinder.axis;
    msg.pose.orientation = tf2::toMsg(
      Eigen::Quaterniond(1.0 + axis.z(), -axis.y(), axis.x(), 0.0).normalized());
    msg.diameter = cylinder.diameter;
    msg.length = cylinder.length;
    return msg;
  }

  static void mark(cv::Mat & image, const Cylinder & found, const std::string & name)
  {
    const cv::Scalar green(0, 255, 0);
    cv::rectangle(image, found.box, green);
    char text[64];
    std::snprintf(
      text, sizeof(text), "%s %.2f m", name.c_str(), found.centre.head<2>().norm());
    cv::putText(
      image, text, {found.box.x, std::max(found.box.y - 5, 12)}, cv::FONT_HERSHEY_SIMPLEX, 0.45,
      green, 1, cv::LINE_AA);
  }

  using Policy = message_filters::sync_policies::ApproximateTime<Image, Image>;

  const double period_;  // [s]
  const int width_;
  const Detector detector_;
  std::optional<rclcpp::Time> last_;
  std::optional<sensor_msgs::msg::CameraInfo> info_;
  message_filters::Subscriber<Image> colour_subscription_, depth_subscription_;
  message_filters::Synchronizer<Policy> synchronizer_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Publisher<CylinderMsg>::SharedPtr sample_publisher_, container_publisher_;
  rclcpp::Publisher<Image>::SharedPtr image_publisher_;
};

}  // namespace anveshika_detection

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_detection::DetectionNode>());
  rclcpp::shutdown();
}
