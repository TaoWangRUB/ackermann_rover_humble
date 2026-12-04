#pragma once

// The ego view's costmap layer: Nav2's costmap (nav_msgs/OccupancyGrid) as
// one small class per cell, optionally merged into larger cells, and
// compressed with zlib for the trip to the Control Center. A class per cell
// instead of the cost keeps the message small: an 8 x 8 m local costmap at
// 5 cm is 25,600 cells, mostly free, and compresses to a few hundred bytes
// to a few kilobytes.
//
// No ROS graph dependencies: the tests build it on its own.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace rover_monitor::ego
{

// What a cell means for the rover. From the value Nav2 writes into the
// OccupancyGrid (costmap_2d's translation of its costs): 0 free, 1-98 cost
// 1-252, 99 inscribed, 100 lethal, -1 unknown.
enum class CostClass : uint8_t
{
  kFree = 0,
  kNear = 1,      // some cost: near an obstacle, the planners keep away
  kTooClose = 2,  // inscribed: the rover's centre here would touch an obstacle
  kObstacle = 3,  // lethal
  kUnknown = 4,
};

CostClass cost_class(int8_t occupancy);

struct ClassGrid
{
  uint32_t width{0};
  uint32_t height{0};
  std::vector<uint8_t> cells;  // CostClass, row by row from cell (0, 0), x fastest
};

// The classes of a `width` x `height` grid (row by row, x fastest), with each
// `factor` x `factor` block merged into one cell that keeps the block's most
// severe class: obstacle, too close, near, unknown, free. A block at the
// grid's far edges holds only the cells there are. Empty when the data does
// not match the size or the factor is 0.
ClassGrid classify_grid(
  const std::vector<int8_t> & data, uint32_t width, uint32_t height, uint32_t factor);

// Writes a costmap patch (map_msgs/OccupancyGridUpdate: x, y, width, height,
// data) into a grid of `grid_width` x `grid_height`. False, and the grid
// unchanged, when the patch does not fit or its data does not match its size.
bool apply_patch(
  std::vector<int8_t> & grid, uint32_t grid_width, uint32_t grid_height,
  int64_t x, int64_t y, uint32_t width, uint32_t height, const std::vector<int8_t> & patch);

// zlib format (RFC 1950), which the page reads with DecompressionStream("deflate").
std::vector<uint8_t> zlib_compress(const std::vector<uint8_t> & data);
// Nothing when the data is not zlib or does not hold exactly `size` bytes.
std::optional<std::vector<uint8_t>> zlib_decompress(
  const std::vector<uint8_t> & data, std::size_t size);

}  // namespace rover_monitor::ego
