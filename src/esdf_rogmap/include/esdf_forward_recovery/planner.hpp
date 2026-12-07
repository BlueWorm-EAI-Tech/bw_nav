#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace esdf_forward_recovery
{

struct Vec
{
  double x{0.0};
  double y{0.0};
  Vec operator+(Vec rhs) const {return {x + rhs.x, y + rhs.y};}
  Vec operator-(Vec rhs) const {return {x - rhs.x, y - rhs.y};}
  Vec operator*(double scale) const {return {x * scale, y * scale};}
};
using Polygon = std::vector<Vec>;

double dot(Vec a, Vec b);
double norm(Vec a);
Vec rotate(Vec p, double yaw);
Polygon hull(Polygon points);
Polygon footprintAt(const Polygon & footprint, Vec position, double yaw);
Polygon intersection(Polygon subject, const Polygon & convex_clip);

struct Grid
{
  unsigned int width;
  unsigned int height;
  double resolution;
  Vec origin;
  double yaw;
  const std::vector<int8_t> & signed_cm;
  const std::vector<int8_t> & visibility;
};

// XY projections of the sensor's +X and +Y axes in odom (including any mount tilt).
struct View
{
  Vec forward;
  Vec left;
  double half_angle;
  bool allows(Vec world_direction) const;
};

enum class Block {None, Unknown, Obstacle, GridBoundary, WorkLimit, NoDirection};
const char * blockName(Block block);

struct Sweep
{
  Block block{Block::None};
  double mean_clearance{0.0};
  double min_clearance{0.0};
  explicit operator bool() const {return block == Block::None;}
};

// Test every cell touched by the continuous convex sweep, including corners and interiors.
// Unknown is allowed only over the portion continuously covered since goal start.
Sweep sweep(
  const Grid & grid, const Polygon & actual_footprint, const Polygon & continuously_covered,
  const Polygon & offsets, double padding, double min_clearance, std::size_t cell_limit);

struct Route
{
  Vec direction;
  double angle{0.0};
  double score{0.0};
  Block block{Block::NoDirection};
  double distance{0.0};
  Vec second_direction;
  double second_angle{0.0};
  double second_distance{0.0};
  explicit operator bool() const {return block == Block::None;}
};

Route search(
  const Grid & grid, const Polygon & actual_footprint, const Polygon & continuously_covered,
  const View & view, double base_yaw, double distance, int angle_samples, double min_clearance,
  std::size_t cell_limit, const std::function<bool()> & expired);

// Includes inertia from measured and preceding commands as well as the requested command.
// The hull spans their individual stopping offsets and possible consecutive travel.
Polygon brakingOffsets(Vec measured, Vec previous, Vec requested, double reaction, double decel);

}  // namespace esdf_forward_recovery
