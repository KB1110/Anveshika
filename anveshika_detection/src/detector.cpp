#include "anveshika_detection/detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>

#include <Eigen/Dense>
#include <opencv2/imgproc.hpp>

namespace anveshika_detection
{

using Eigen::Vector2d;
using Eigen::Vector3d;

namespace
{
constexpr double MIN_ELONGATION = 1.5;  // to see in the picture which way a sample points
constexpr double MARGIN = 0.08;         // of a sample's length, to leave out at each end
constexpr double MIDDLE_PART = 0.6;     // of a sample's width, without its blurry edges
constexpr double END_ON = 0.35;         // sine of the angle to a sample's axis. Its length is unclear below
constexpr int BINS = 10;                // along a sample
constexpr double MAX_MISFIT = 0.04;     // [m], of a container's surface

bool known(float depth) {return std::isfinite(depth) && depth > 0.0f;}

template<typename T>
T median(std::vector<T> & values)
{
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

/// The pixels of each connected area with this colour, the largest area first.
std::vector<std::vector<cv::Point>> areas(
  const Picture & picture, const Colour & colour, int min_pixels, int gap)
{
  cv::Mat hsv, mask;
  cv::cvtColor(picture.colour, hsv, cv::COLOR_BGR2HSV);
  const auto between = [&](int from, int to) {
      cv::Mat part;
      cv::inRange(
        hsv, cv::Scalar(from, colour.min_saturation, colour.min_value), cv::Scalar(to, 255, 255),
        part);
      return part;
    };
  mask = colour.from_hue <= colour.to_hue ? between(colour.from_hue, colour.to_hue) :
    cv::Mat(between(colour.from_hue, 179) | between(0, colour.to_hue));
  cv::Mat joined;
  cv::morphologyEx(
    mask, joined, cv::MORPH_CLOSE,
    cv::getStructuringElement(cv::MORPH_RECT, cv::Size(gap, gap)));
  cv::Mat labels;
  std::vector<std::vector<cv::Point>> found(cv::connectedComponents(joined, labels));
  for (int row = 0; row < labels.rows; ++row) {
    for (int column = 0; column < labels.cols; ++column) {
      if (const int label = labels.at<int>(row, column); label && mask.at<uint8_t>(row, column)) {
        found[label].emplace_back(column, row);
      }
    }
  }
  found.erase(
    std::remove_if(
      found.begin(), found.end(),
      [&](const auto & area) {return static_cast<int>(area.size()) < min_pixels;}),
    found.end());
  std::sort(
    found.begin(), found.end(),
    [](const auto & a, const auto & b) {return a.size() > b.size();});
  return found;
}

/// The inverse depth on a sample's centre line, from its pixels between two points on that line.
/// It changes evenly in the picture, as the line is straight in space.
std::optional<Vector2d> fit_inverse_depth(
  const Picture & picture, const std::vector<cv::Point> & pixels, const Vector2d & middle,
  const Vector2d & along, double half_width, double from, double to)
{
  std::array<std::vector<float>, BINS> depths;
  const Vector2d across(-along.y(), along.x());
  for (const auto & pixel : pixels) {
    const Vector2d away = Vector2d(pixel.x, pixel.y) - middle;
    const double part = (along.dot(away) - from) / (to - from);
    const float depth = picture.depth.at<float>(pixel);
    if (part >= 0.0 && part < 1.0 && std::abs(across.dot(away)) < half_width && known(depth)) {
      depths[static_cast<int>(part * BINS)].push_back(depth);
    }
  }
  Eigen::Matrix2d a = Eigen::Matrix2d::Zero();
  Vector2d b = Vector2d::Zero();
  int used = 0;
  for (int i = 0; i < BINS; ++i) {
    if (!depths[i].empty()) {
      ++used;
      const double weight = depths[i].size();
      const Vector2d terms(1.0, from + (i + 0.5) / BINS * (to - from));
      a += weight * terms * terms.transpose();
      b += weight * terms / median(depths[i]);
    }
  }
  if (used < 2) {
    return std::nullopt;
  }
  return Vector2d(a.ldlt().solve(b));
}

/// The point on the line through a point along a direction (unit length) that is nearest to a ray
/// from the camera.
Vector3d nearest_on_line(const Vector3d & point, const Vector3d & direction, const Vector3d & ray)
{
  const Vector3d r = ray.normalized();
  const double along = direction.dot(r);
  const double t = (along * r.dot(point) - direction.dot(point)) / (1.0 - along * along);
  return point + t * direction;
}

Vector3d upwards(const Vector3d & axis) {return axis.z() < 0.0 ? Vector3d(-axis) : axis;}
}  // namespace

Picture Picture::shrink(int factor) const
{
  Picture small = *this;
  const cv::Size size(colour.cols / factor, colour.rows / factor);
  const cv::Rect used(0, 0, size.width * factor, size.height * factor);
  cv::resize(colour(used), small.colour, size, 0, 0, cv::INTER_AREA);
  small.depth.create(size, CV_32F);
  std::vector<float> depths;
  for (int row = 0; row < size.height; ++row) {
    for (int column = 0; column < size.width; ++column) {
      depths.clear();
      for (int y = row * factor; y < (row + 1) * factor; ++y) {
        const float * line = depth.ptr<float>(y);
        for (int x = column * factor; x < (column + 1) * factor; ++x) {
          if (known(line[x])) {
            depths.push_back(line[x]);
          }
        }
      }
      small.depth.at<float>(row, column) = depths.empty() ? 0.0f : median(depths);
    }
  }
  small.focal_x /= factor;
  small.focal_y /= factor;
  small.centre_x = (centre_x + 0.5) / factor - 0.5;
  small.centre_y = (centre_y + 0.5) / factor - 0.5;
  return small;
}

std::vector<Cylinder> Detector::samples(const Picture & picture) const
{
  std::vector<Cylinder> found;
  for (const auto & area : areas(picture, settings_.sample_colour, settings_.min_pixels, 3)) {
    if (const auto sample = measure_sample(picture, area)) {
      found.push_back(*sample);
    }
  }
  return found;
}

std::optional<Cylinder> Detector::measure_sample(
  const Picture & picture, const std::vector<cv::Point> & pixels) const
{
  const cv::Rect box = cv::boundingRect(pixels);
  if (box.x < 2 || box.y < 2 || box.br().x > picture.colour.cols - 2 ||
    box.br().y > picture.colour.rows - 2)
  {
    return std::nullopt;  // partly out of the picture
  }

  // Its middle, direction and size in the picture
  Vector2d middle = Vector2d::Zero();
  for (const auto & pixel : pixels) {
    middle += Vector2d(pixel.x, pixel.y) / pixels.size();
  }
  Eigen::Matrix2d spread = Eigen::Matrix2d::Zero();
  for (const auto & pixel : pixels) {
    const Vector2d away = Vector2d(pixel.x, pixel.y) - middle;
    spread += away * away.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> axes(spread);
  const Vector2d along = axes.eigenvectors().col(1), across = axes.eigenvectors().col(0);
  const auto extent = [&](const Vector2d & direction) {
      std::vector<double> at;
      at.reserve(pixels.size());
      for (const auto & pixel : pixels) {
        at.push_back(direction.dot(Vector2d(pixel.x, pixel.y) - middle));
      }
      std::sort(at.begin(), at.end());
      const size_t odd = at.size() / 200;  // stray pixels
      return std::pair<double, double>(at[odd] - 0.5, at[at.size() - 1 - odd] + 0.5);
    };
  const auto [start, end] = extent(along);
  const auto [left, right] = extent(across);
  const double width = right - left;
  middle += across * (left + right) / 2;  // on the centre line

  const double radius = settings_.sample_diameter / 2;
  const double centre = (start + end) / 2;
  const auto ray = [&](double at) {
      const Vector2d pixel = middle + at * along;
      return picture.ray(pixel.x(), pixel.y());
    };
  const Vector3d view = ray(centre).normalized();
  Vector2d line;  // the inverse depth on the centre line is line[0] + line[1] * at
  const auto surface = [&](double at) -> Vector3d {return ray(at) / (line[0] + line[1] * at);};
  Vector3d axis;              // in the camera's frame, from start to end
  double facing = 0.0;        // 0 when seen from the side
  double face = 0.0;          // [pixels], of the end face that is in view
  for (int i = 0; i < 4; ++i) {
    // Leave out the end face, which is at the end that is nearer to the camera
    const double margin = MARGIN * (end - start - face);
    const auto fit = fit_inverse_depth(
      picture, pixels, middle, along, MIDDLE_PART * width / 2,
      start + margin + (facing > 0.0 ? face : 0.0), end - margin - (facing < 0.0 ? face : 0.0));
    if (!fit || (*fit)[0] + (*fit)[1] * start <= 0.0 || (*fit)[0] + (*fit)[1] * end <= 0.0) {
      return std::nullopt;
    }
    line = *fit;
    if (end - start > MIN_ELONGATION * width) {
      axis = (surface(end) - surface(start)).normalized();
    } else {
      // Seen from its end. It cannot stand, as the camera is not above it, so it lies this way
      Vector3d level = picture.camera.linear() * view;
      level.z() = 0.0;
      axis = picture.camera.linear().transpose() * level.normalized();
      axis *= axis.dot(ray(end) - ray(start)) < 0.0 ? -1.0 : 1.0;
    }
    facing = view.dot(axis);
    face = std::min(
      settings_.sample_diameter * std::abs(facing) * picture.focal_x / surface(centre).z(),
      0.6 * (end - start));
  }
  if (std::abs(facing) > 0.995) {
    return std::nullopt;
  }
  const double from_side = std::sqrt(1.0 - facing * facing);
  // From the visible surface to the axis. It is less than the radius, as the surface curves away
  const Vector3d inwards = (view - facing * axis) / from_side;
  const Vector3d on_axis = surface(centre) + 0.94 * radius * inwards;
  // The rays of its ends pass the edges of its end faces, so they meet the axis beyond the ends
  const auto end_point = [&](double at, double outwards) -> Vector3d {
      const double along_axis = std::abs(ray(at).normalized().dot(axis));
      const double beyond = radius * along_axis / std::sqrt(1.0 - along_axis * along_axis);
      return nearest_on_line(on_axis, axis, ray(at)) - outwards * beyond * axis;
    };
  const Vector3d first = end_point(start, -1.0), last = end_point(end, 1.0);
  const double length = (last - first).dot(axis);
  const double diameter = width / picture.focal_x * on_axis.z();

  // Allow for errors of a pixel at each side
  const double pixel = 2 * on_axis.z() / picture.focal_x;
  const auto fits = [&](double measured, double real, double extra) {
      return std::abs(measured - real) < settings_.tolerance * real + extra;
    };
  if (!fits(diameter, settings_.sample_diameter, pixel) ||
    (from_side > END_ON && !fits(length, settings_.sample_length, pixel / from_side)))
  {
    return std::nullopt;
  }
  return Cylinder{
    picture.camera * Vector3d((first + last) / 2), upwards(picture.camera.linear() * axis),
    settings_.sample_diameter, settings_.sample_length, box};
}

std::optional<Cylinder> Detector::container(const Picture & picture) const
{
  for (const auto & area : areas(picture, settings_.container_colour, settings_.min_pixels, 7)) {
    if (const auto container = measure_container(picture, area)) {
      return container;
    }
  }
  return std::nullopt;
}

std::optional<Cylinder> Detector::measure_container(
  const Picture & picture, const std::vector<cv::Point> & pixels) const
{
  const cv::Rect box = cv::boundingRect(pixels);
  if (box.x < 2 || box.y < 2 || box.br().x > picture.colour.cols - 2) {
    return std::nullopt;  // only the lower part may be out of the picture
  }

  // Points on its outside at the front and its inside at the back, which are on the same circle
  // when seen from above. Averages of a few pixels, as the depth is noisy
  constexpr int BLOCK = 4;
  std::map<std::pair<int, int>, std::pair<Vector3d, int>> blocks;
  for (const auto & pixel : pixels) {
    if (const float depth = picture.depth.at<float>(pixel); known(depth)) {
      auto & [sum, count] =
        blocks.try_emplace({pixel.x / BLOCK, pixel.y / BLOCK}, Vector3d::Zero(), 0).first->second;
      sum += depth * picture.ray(pixel.x, pixel.y);
      ++count;
    }
  }
  std::vector<Vector2d> points;
  std::vector<double> distances;
  const Vector2d eye = picture.camera.translation().head<2>();
  for (const auto & [at, block] : blocks) {
    if (block.second > BLOCK * BLOCK / 2) {
      points.push_back((picture.camera * Vector3d(block.first / block.second)).head<2>());
      distances.push_back((points.back() - eye).norm());
    }
  }
  if (points.size() < 4) {
    return std::nullopt;
  }

  // Start behind the front, in the middle of what is visible
  const double radius = settings_.container_diameter / 2;
  const Vector3d ahead = picture.camera.linear() * picture.ray(box.x + box.width / 2.0,
      box.y + box.height / 2.0);
  auto sorted = distances;
  std::sort(sorted.begin(), sorted.end());
  Vector2d centre =
    eye + ahead.head<2>().normalized() * (sorted[sorted.size() / 5] + 0.8 * radius);
  std::vector<double> misfits(points.size());
  for (int i = 0; i < 15; ++i) {
    Eigen::Matrix2d a = Eigen::Matrix2d::Zero();
    Vector2d b = Vector2d::Zero();
    for (size_t j = 0; j < points.size(); ++j) {
      const Vector2d away = points[j] - centre;
      const double distance = std::max(away.norm(), 1e-6);
      const Vector2d direction = away / distance;
      const double misfit = distance - radius;
      misfits[j] = std::abs(misfit);
      const double weight = 1.0 / std::max(misfits[j], MAX_MISFIT / 2);  // less for outliers
      a += weight * direction * direction.transpose();
      b += weight * misfit * direction;
    }
    const Vector2d move = a.ldlt().solve(b);
    if (!move.allFinite()) {
      return std::nullopt;
    }
    centre += move;
    if (move.norm() < 1e-5) {
      break;
    }
  }
  if (median(misfits) > MAX_MISFIT) {
    return std::nullopt;
  }

  // Its edges, from where the rays of its highest and lowest pixels go through the cylinder: the
  // back of the rim and the front of the bottom
  std::map<int, std::pair<int, int>> columns;
  for (const auto & pixel : pixels) {
    auto & [top, bottom] = columns.try_emplace(pixel.x, pixel.y, pixel.y).first->second;
    top = std::min(top, pixel.y);
    bottom = std::max(bottom, pixel.y);
  }
  const Vector3d origin = picture.camera.translation();
  std::vector<double> tops, bottoms;
  const auto height = [&](double column, double row, bool back) -> std::optional<double> {
      const Vector3d ray = picture.camera.linear() * picture.ray(column, row);
      const double speed = ray.head<2>().norm();
      const double nearest = ray.head<2>().dot(centre - eye) / speed;
      const double off = std::sqrt(std::max((centre - eye).squaredNorm() - nearest * nearest, 0.0));
      if (off > 0.7 * radius) {  // too near its sides
        return std::nullopt;
      }
      const double half = std::sqrt(radius * radius - off * off);
      return (origin + ray * (nearest + (back ? half : -half)) / speed).z();
    };
  for (const auto & [column, rows] : columns) {
    auto top = height(column, rows.first - 0.5, true);
    if (top && *top > origin.z()) {  // seen from below, the front of the rim hides the back
      top = height(column, rows.first - 0.5, false);
    }
    const auto bottom = height(column, rows.second + 0.5, false);
    if (top && bottom) {
      tops.push_back(*top);
      bottoms.push_back(*bottom);
    }
  }
  if (tops.empty()) {
    return std::nullopt;
  }
  const double top = median(tops), measured = top - median(bottoms);
  const double diameter =
    box.width / picture.focal_x * (picture.camera.inverse() * Vector3d(centre.x(), centre.y(), top)).z();
  const double extra = 2 * diameter / box.width;
  const bool cut = box.br().y > picture.colour.rows - 2;
  if (std::abs(diameter - 2 * radius) > settings_.tolerance * 2 * radius + extra ||
    measured > (1 + settings_.tolerance) * settings_.container_height + extra ||
    (!cut && measured < (1 - settings_.tolerance) * settings_.container_height - extra))
  {
    return std::nullopt;
  }
  return Cylinder{
    {centre.x(), centre.y(), top - settings_.container_height / 2}, Vector3d::UnitZ(),
    settings_.container_diameter, settings_.container_height, box};
}

}  // namespace anveshika_detection
