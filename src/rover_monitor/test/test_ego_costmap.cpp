// The ego view's costmap layer (ego_costmap.cpp): Nav2's occupancy values as
// classes, merged cells, patches, and the zlib round trip.

#include <gtest/gtest.h>

#include "rover_monitor/ego_costmap.hpp"

#include <cstdint>
#include <vector>

using rover_monitor::ego::CostClass;
using rover_monitor::ego::apply_patch;
using rover_monitor::ego::classify_grid;
using rover_monitor::ego::cost_class;
using rover_monitor::ego::zlib_compress;
using rover_monitor::ego::zlib_decompress;

namespace
{

constexpr auto kFree = static_cast<uint8_t>(CostClass::kFree);
constexpr auto kNear = static_cast<uint8_t>(CostClass::kNear);
constexpr auto kTooClose = static_cast<uint8_t>(CostClass::kTooClose);
constexpr auto kObstacle = static_cast<uint8_t>(CostClass::kObstacle);
constexpr auto kUnknown = static_cast<uint8_t>(CostClass::kUnknown);

// Nav2's local costmap in the warehouse: 8 x 8 m at 5 cm (160 x 160 cells),
// a wall along one side with its inflation bands, a box in front of the
// rover, the far corner unknown.
std::vector<int8_t> warehouse_costmap()
{
  std::vector<int8_t> data(160 * 160, 0);
  auto at = [&data](int x, int y) -> int8_t & {return data[y * 160 + x];};
  for (int y = 0; y < 160; ++y) {
    at(0, y) = 100;
    at(1, y) = 100;
    at(2, y) = 99;
    at(3, y) = 99;
    for (int x = 4; x < 8; ++x) {
      at(x, y) = static_cast<int8_t>(90 - (x - 4) * 20);
    }
  }
  for (int y = 100; y < 110; ++y) {
    for (int x = 70; x < 80; ++x) {
      at(x, y) = 100;
    }
    for (int x = 66; x < 70; ++x) {
      at(x, y) = 99;
      at(x + 14, y) = 99;
    }
  }
  for (int y = 140; y < 160; ++y) {
    for (int x = 120; x < 160; ++x) {
      at(x, y) = -1;
    }
  }
  return data;
}

}  // namespace

TEST(EgoCostmap, NavTwoOccupancyValuesBecomeClasses)
{
  EXPECT_EQ(cost_class(0), CostClass::kFree);
  EXPECT_EQ(cost_class(1), CostClass::kNear);
  EXPECT_EQ(cost_class(50), CostClass::kNear);
  EXPECT_EQ(cost_class(98), CostClass::kNear);
  EXPECT_EQ(cost_class(99), CostClass::kTooClose);
  EXPECT_EQ(cost_class(100), CostClass::kObstacle);
  EXPECT_EQ(cost_class(-1), CostClass::kUnknown);
  // Values Nav2 never writes are not guessed as free.
  EXPECT_EQ(cost_class(-7), CostClass::kUnknown);
  EXPECT_EQ(cost_class(101), CostClass::kUnknown);
}

TEST(EgoCostmap, UnmergedGridKeepsEveryCell)
{
  const std::vector<int8_t> data = {0, 50, 99, 100, -1, 0};
  const auto grid = classify_grid(data, 3, 2, 1);
  EXPECT_EQ(grid.width, 3u);
  EXPECT_EQ(grid.height, 2u);
  EXPECT_EQ(grid.cells, (std::vector<uint8_t>{kFree, kNear, kTooClose, kObstacle, kUnknown, kFree}));
}

TEST(EgoCostmap, MergedCellsKeepTheMostSevereClass)
{
  // 4 x 2 merged 2 x 2: the left block holds a free and a near cell, the
  // right block an unknown and an obstacle cell.
  const std::vector<int8_t> data = {
    0, 30, -1, 0,
    0, 0, 0, 100,
  };
  const auto grid = classify_grid(data, 4, 2, 2);
  EXPECT_EQ(grid.width, 2u);
  EXPECT_EQ(grid.height, 1u);
  EXPECT_EQ(grid.cells, (std::vector<uint8_t>{kNear, kObstacle}));
}

TEST(EgoCostmap, SeverityOrderIsObstacleTooCloseNearUnknownFree)
{
  auto merged = [](int8_t a, int8_t b) {
      return classify_grid({a, b}, 2, 1, 2).cells.at(0);
    };
  EXPECT_EQ(merged(99, 100), kObstacle);
  EXPECT_EQ(merged(99, 50), kTooClose);
  EXPECT_EQ(merged(-1, 50), kNear);
  EXPECT_EQ(merged(-1, 0), kUnknown);
  EXPECT_EQ(merged(0, 0), kFree);
}

TEST(EgoCostmap, PartialBlocksAtTheFarEdgesAreKept)
{
  // 3 x 3 merged 2 x 2 is 2 x 2; the last column and row hold one cell each.
  const std::vector<int8_t> data = {
    0, 0, 100,
    0, 0, 0,
    -1, 0, 99,
  };
  const auto grid = classify_grid(data, 3, 3, 2);
  EXPECT_EQ(grid.width, 2u);
  EXPECT_EQ(grid.height, 2u);
  EXPECT_EQ(grid.cells, (std::vector<uint8_t>{kFree, kObstacle, kUnknown, kTooClose}));
}

TEST(EgoCostmap, DataThatDoesNotMatchTheSizeGivesNoGrid)
{
  EXPECT_TRUE(classify_grid({0, 0, 0}, 2, 2, 1).cells.empty());
  EXPECT_TRUE(classify_grid({0, 0, 0, 0}, 2, 2, 0).cells.empty());
  EXPECT_TRUE(classify_grid({}, 0, 0, 1).cells.empty());
}

TEST(EgoCostmap, PatchIsWrittenWhereNavTwoPutsIt)
{
  std::vector<int8_t> grid(4 * 3, 0);
  // 2 x 2 at (1, 1)
  ASSERT_TRUE(apply_patch(grid, 4, 3, 1, 1, 2, 2, {100, 99, -1, 50}));
  EXPECT_EQ(grid, (std::vector<int8_t>{
    0, 0, 0, 0,
    0, 100, 99, 0,
    0, -1, 50, 0,
  }));
}

TEST(EgoCostmap, PatchThatDoesNotFitLeavesTheGridAlone)
{
  const std::vector<int8_t> before(4 * 3, 7);
  std::vector<int8_t> grid = before;
  EXPECT_FALSE(apply_patch(grid, 4, 3, 3, 1, 2, 2, {1, 2, 3, 4}));   // off the right edge
  EXPECT_FALSE(apply_patch(grid, 4, 3, 0, 2, 2, 2, {1, 2, 3, 4}));   // off the bottom
  EXPECT_FALSE(apply_patch(grid, 4, 3, -1, 0, 2, 2, {1, 2, 3, 4}));  // negative
  EXPECT_FALSE(apply_patch(grid, 4, 3, 0, 0, 2, 2, {1, 2, 3}));      // short data
  EXPECT_FALSE(apply_patch(grid, 4, 2, 0, 0, 2, 2, {1, 2, 3, 4}));   // grid size wrong
  EXPECT_EQ(grid, before);
}

TEST(EgoCostmap, ZlibRoundTrip)
{
  const auto grid = classify_grid(warehouse_costmap(), 160, 160, 1);
  const auto packed = zlib_compress(grid.cells);
  ASSERT_FALSE(packed.empty());
  // RFC 1950 header: CMF 0x78, which DecompressionStream("deflate") reads.
  EXPECT_EQ(packed.at(0), 0x78);
  const auto unpacked = zlib_decompress(packed, grid.cells.size());
  ASSERT_TRUE(unpacked.has_value());
  EXPECT_EQ(*unpacked, grid.cells);
}

TEST(EgoCostmap, WrongSizeOrGarbageDoesNotDecompress)
{
  const auto packed = zlib_compress(std::vector<uint8_t>(100, kFree));
  EXPECT_FALSE(zlib_decompress(packed, 99).has_value());
  EXPECT_FALSE(zlib_decompress(packed, 101).has_value());
  EXPECT_FALSE(zlib_decompress({1, 2, 3, 4}, 100).has_value());
}

TEST(EgoCostmap, TheLocalCostmapFitsInAFewKilobytes)
{
  // 25,600 cells, 25.6 KB raw: the budget is 1-3 KB per message at 1 Hz.
  const auto grid = classify_grid(warehouse_costmap(), 160, 160, 1);
  const auto packed = zlib_compress(grid.cells);
  EXPECT_LT(packed.size(), 3000u) << packed.size() << " bytes";
  // Merged 2 x 2 (10 cm cells) is a quarter of the cells.
  const auto coarse = classify_grid(warehouse_costmap(), 160, 160, 2);
  EXPECT_EQ(coarse.width, 80u);
  EXPECT_LT(zlib_compress(coarse.cells).size(), packed.size());
}
