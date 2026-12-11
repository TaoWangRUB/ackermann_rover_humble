// Space a planar range scan has seen, with a memory (ROS-free): the view rule of lane borrowing
// (D17).
//
// A grid in one frame (the plugin uses the local costmap's frame and cell size), cells of
// `resolution` on multiples of it, that keeps for each cell the time it was last seen. A scan
// marks every cell along each ray from the sensor up to the ray's range, at most max_range (where
// the costmap stops marking; beyond it an obstacle would not be in the costmap, so the space does
// not count as seen): a NaN ray, -inf and a return nearer than range_min mark nothing; +inf and a
// return beyond range_max (nothing in range) mark up to min(max_range, range_max); the cell of a
// hit counts as seen, nothing behind it. A cell counts as seen at time t_now if it was seen within
// memory_s before it.
//
// The window: window_cells x window_cells slots. A cell (i, j) is kept in slot (i mod n, j mod n)
// together with its own indices, so the grid follows the rover without moving or reallocating
// anything: a cell n cells away from a kept one takes over its slot, and a query of a cell whose
// slot holds another cell finds it not seen. With n cells of the costmap's width the memory covers
// the costmap's rolling window around the rover. All memory is allocated by configure().
//
// The footprint (D17 as built 2026-12-11): the view check asks for every cell whose square
// overlaps the area of the costmap's footprint polygon at a pose (not only the cells along its
// edges: a pass must not start into space of which only an outline was seen), and a scan marks the
// same cells where the rover stood when it was taken (the rover's own place is free). The cells are
// found column by column: the polygon clipped to the column's x interval, its y extent there, the
// cells of the column within it. Exact for a convex polygon (the stack's rectangle); for a
// non-convex one the cells between its lowest and highest point in each column, a superset.
#ifndef FRENET_PURSUIT_CONTROLLER__SEEN_SPACE_HPP_
#define FRENET_PURSUIT_CONTROLLER__SEEN_SPACE_HPP_

#include <cstdint>
#include <limits>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

/// The rays of one scan in the sensor's frame (x forward, angles counter-clockwise): ray i points
/// at angle_min + i * angle_increment; returns outside [range_min, range_max] as described above.
struct ScanRays
{
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{std::numeric_limits<double>::infinity()};
  std::vector<float> ranges;
};

class SeenSpace
{
public:
  SeenSpace() = default;
  SeenSpace(double resolution, int window_cells) {configure(resolution, window_cells);}

  /// Allocates the window (resolution > 0, window_cells >= 1) and forgets everything.
  void configure(double resolution, int window_cells);
  /// Forgets everything (no allocation).
  void clear();
  bool configured() const {return !slots_.empty();}
  double resolution() const {return res_;}
  int windowCells() const {return n_;}

  /// Marks the scan taken from the sensor at (sx, sy) heading syaw (grid frame) at time t.
  /// Returns the number of cells written.
  int markScan(
    const ScanRays & scan, double sx, double sy, double syaw, double max_range, double t);
  /// Marks every cell whose square overlaps the circle.
  void markCircle(double cx, double cy, double radius, double t);
  /// Marks every cell whose square overlaps the polygon's area (the rover's own footprint where it
  /// stood; vertices in the grid frame, either orientation). Returns the number of cells marked.
  int markPolygon(const std::vector<Point2> & polygon, double t);

  /// The cell holding (x, y) was seen within memory_s before t_now.
  bool seen(double x, double y, double t_now, double memory_s) const;
  /// Every cell whose square overlaps the circle was seen within memory_s before t_now.
  bool circleSeen(double cx, double cy, double radius, double t_now, double memory_s) const;
  /// Every cell whose square overlaps the polygon's area was seen within memory_s before t_now
  /// (false for fewer than three vertices).
  bool polygonSeen(const std::vector<Point2> & polygon, double t_now, double memory_s) const;

private:
  struct Slot
  {
    std::int32_t i;
    std::int32_t j;
    double t;
  };
  static constexpr std::int32_t kEmpty = std::numeric_limits<std::int32_t>::min();

  std::int32_t cellOf(double v) const;
  Slot & slot(std::int32_t i, std::int32_t j);
  const Slot & slot(std::int32_t i, std::int32_t j) const;
  void mark(std::int32_t i, std::int32_t j, double t);
  bool cellSeen(std::int32_t i, std::int32_t j, double t_now, double memory_s) const;
  /// Calls visit(i, j) for every cell whose square overlaps the polygon's area (see the top of
  /// this file) until visit returns false; returns false then, else true.
  template<typename Visit>
  bool forEachPolygonCell(const std::vector<Point2> & polygon, Visit && visit) const;
  /// Marks the cells the segment from (x0, y0) to (x1, y1) passes through, both end cells included.
  int markSegment(double x0, double y0, double x1, double y1, double t);

  double res_{0.05};
  int n_{0};
  std::vector<Slot> slots_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__SEEN_SPACE_HPP_
