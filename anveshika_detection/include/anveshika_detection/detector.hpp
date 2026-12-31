#ifndef ANVESHIKA_DETECTION__DETECTOR_HPP_
#define ANVESHIKA_DETECTION__DETECTOR_HPP_

#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace anveshika_detection
{

/// A colour in OpenCV's HSV: hue 0 to 179, saturation and value 0 to 255.
struct Colour
{
  int from_hue, to_hue;  // from > to goes through 0, as for red
  int min_saturation, min_value;
};

struct DetectorSettings
{
  Colour sample_colour{170, 8, 120, 40};
  Colour container_colour{100, 130, 120, 30};
  double sample_diameter = 0.05;     // [m]
  double sample_length = 0.20;       // [m]
  double container_diameter = 0.30;  // [m]
  double container_height = 0.30;    // [m]
  double tolerance = 0.35;           // part by which a measured size may be off
  int min_pixels = 40;
};

/// A colour picture with the depth of each pixel, and the camera that took it.
struct Picture
{
  cv::Mat colour;            // 8 bit BGR
  cv::Mat depth;             // float, [m] along the camera's axis. 0, infinite or NaN: unknown
  double focal_x, focal_y;   // [pixels]
  double centre_x, centre_y;
  Eigen::Isometry3d camera;  // its pose (x right, y down, z forward), with z of the frame up

  /// A smaller copy, for speed. Each pixel gets the median depth of those it replaces.
  Picture shrink(int factor) const;

  Eigen::Vector3d ray(double column, double row) const  // with a depth of 1, in the camera's frame
  {
    return {(column - centre_x) / focal_x, (row - centre_y) / focal_y, 1.0};
  }
};

struct Cylinder
{
  Eigen::Vector3d centre;
  Eigen::Vector3d axis;  // unit length, not pointing down
  double diameter, length;
  cv::Rect box;          // in the picture
};

/// Finds cylinders of known colour and size. Their positions are in the frame of the camera's pose.
class Detector
{
public:
  explicit Detector(const DetectorSettings & settings = {})
  : settings_(settings) {}

  /// All samples that the picture shows completely, the largest in the picture first.
  std::vector<Cylinder> samples(const Picture & picture) const;

  /// An upright container, open at the top. Its lower part may be out of the picture.
  std::optional<Cylinder> container(const Picture & picture) const;

private:
  std::optional<Cylinder> measure_sample(
    const Picture & picture, const std::vector<cv::Point> & pixels) const;
  std::optional<Cylinder> measure_container(
    const Picture & picture, const std::vector<cv::Point> & pixels) const;

  DetectorSettings settings_;
};

}  // namespace anveshika_detection

#endif  // ANVESHIKA_DETECTION__DETECTOR_HPP_
