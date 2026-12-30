// Height grid around the rover, and how hard each part of it is to drive over.
#ifndef ANVESHIKA_TERRAIN__TERRAIN_GRID_HPP_
#define ANVESHIKA_TERRAIN__TERRAIN_GRID_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace anveshika_terrain
{

constexpr int8_t UNKNOWN = -1;
constexpr int8_t NO_GO = 100;

struct TerrainSettings
{
  double size = 20.0;           // side of the square around the rover [m]
  double resolution = 0.1;      // [m]
  double free_slope = 20.0;     // [deg], costs nothing
  double max_slope = 40.0;      // [deg], no-go
  double slope_radius = 0.3;    // slope is measured over a disc of this radius [m]
  double detail_radius = 0.2;   // and over this one, to find rocks and steps [m]
  double max_detail_slope = 43.0;  // [deg], no-go there. Higher, as it is measured less exactly
  double min_drop = 0.1;        // smaller hidden drops are ignored [m]
  double wall_distance = 1.0;   // a hidden drop is no-go if a no-go slope is this close [m]
  int hidden_cost = 80;         // cost of the other hidden drops
  double smoothing = 0.4;       // weight of a new height against the old one
};

/// A depth image as points in the map frame, row by row from the top.
struct DepthImage
{
  int rows = 0;
  int columns = 0;
  std::vector<Eigen::Vector3d> points;  // NaN where unusable
  std::vector<uint8_t> hit;  // 0 where the ray ended at the range limit without reaching anything
  Eigen::Vector3d camera = Eigen::Vector3d::Zero();
};

/// A square grid that follows the rover. Cells are numbered row by row, as in OccupancyGrid.
///
/// Every cell holds the measured ground height. For ground that was never seen it holds the
/// lowest camera ray that passed over it. If a ray came down lower than the ground in front
/// of the hidden part, the cell is a drop, and holds the level of that ground. Behind a rock
/// rays do not come down that low.
class TerrainGrid
{
public:
  explicit TerrainGrid(const TerrainSettings & settings = TerrainSettings());

  /// Centre the grid on the rover, keeping what is still inside.
  void move_to(double x, double y);

  /// Fill in the ground under the rover, which the camera has not seen at the start.
  void add_standing_ground(const std::vector<Eigen::Vector3d> & points);

  void add_image(const DepthImage & image);

  /// 0 (easy) to 100 (no-go) for each cell, or -1 where nothing is known.
  std::vector<int8_t> cost() const;

  /// Rise per metre along the map's x and y of the plane fitted to the ground around a cell,
  /// or NaN where too little was seen.
  Eigen::Vector2d gradient(int cell) const {return gradient(cell, slope_disc_);}

  /// The cell at a place in the map, or nothing if that is outside the grid.
  std::optional<int> cell_at(double x, double y) const;

  /// Middle of a cell, at the ground's height or that of the lowest ray over it.
  Eigen::Vector3d surface(int cell) const;

  /// Corner of cell 0 in the map.
  Eigen::Vector2d origin() const {return corner_.cast<double>() * settings_.resolution;}

  int width() const {return width_;}
  double resolution() const {return settings_.resolution;}
  const std::vector<double> & heights() const {return height_;}
  bool is_drop(int cell) const;

private:
  struct Offset {int x, y;};
  std::vector<Offset> disc(double radius) const;

  Eigen::Vector2d gradient(int cell, const std::vector<Offset> & disc) const;
  void add_heights(const DepthImage & image);
  void add_rays(const DepthImage & image);
  double lowest_ground_before(
    const Eigen::Vector3d & camera, const Eigen::Vector2d & direction, double reach) const;
  /// Calls visit(cell) for the cells at these offsets that are inside the grid.
  template<typename Visit>
  void around(int cell, const std::vector<Offset> & offsets, Visit visit) const;

  TerrainSettings settings_;
  int width_;
  std::vector<Offset> slope_disc_, detail_disc_, wall_disc_;
  Eigen::Vector2i corner_ = Eigen::Vector2i::Zero();  // number of cell 0 in the map
  std::vector<double> height_;     // NaN: not seen
  std::vector<double> ray_;        // infinity: no ray
  std::vector<double> drop_from_;  // NaN: not a drop
};

}  // namespace anveshika_terrain

#endif  // ANVESHIKA_TERRAIN__TERRAIN_GRID_HPP_
