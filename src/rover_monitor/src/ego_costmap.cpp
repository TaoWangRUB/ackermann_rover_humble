#include "rover_monitor/ego_costmap.hpp"

#include <zlib.h>

#include <algorithm>

namespace rover_monitor::ego
{

namespace
{

// How much a class matters when cells are merged: higher wins.
int severity(uint8_t cost)
{
  switch (static_cast<CostClass>(cost)) {
    case CostClass::kObstacle: return 4;
    case CostClass::kTooClose: return 3;
    case CostClass::kNear: return 2;
    case CostClass::kUnknown: return 1;
    case CostClass::kFree:
    default: return 0;
  }
}

}  // namespace

CostClass cost_class(int8_t occupancy)
{
  if (occupancy == 0) {
    return CostClass::kFree;
  }
  if (occupancy >= 1 && occupancy <= 98) {
    return CostClass::kNear;
  }
  if (occupancy == 99) {
    return CostClass::kTooClose;
  }
  if (occupancy == 100) {
    return CostClass::kObstacle;
  }
  // -1, and anything Nav2 does not write.
  return CostClass::kUnknown;
}

ClassGrid classify_grid(
  const std::vector<int8_t> & data, uint32_t width, uint32_t height, uint32_t factor)
{
  ClassGrid out;
  if (factor == 0 || width == 0 || height == 0 ||
    data.size() != static_cast<std::size_t>(width) * height)
  {
    return out;
  }
  out.width = (width + factor - 1) / factor;
  out.height = (height + factor - 1) / factor;
  out.cells.assign(static_cast<std::size_t>(out.width) * out.height,
    static_cast<uint8_t>(CostClass::kFree));

  for (uint32_t y = 0; y < height; ++y) {
    const std::size_t row = static_cast<std::size_t>(y) * width;
    const std::size_t out_row = static_cast<std::size_t>(y / factor) * out.width;
    for (uint32_t x = 0; x < width; ++x) {
      const auto cost = static_cast<uint8_t>(cost_class(data[row + x]));
      uint8_t & cell = out.cells[out_row + x / factor];
      if (severity(cost) > severity(cell)) {
        cell = cost;
      }
    }
  }
  return out;
}

bool apply_patch(
  std::vector<int8_t> & grid, uint32_t grid_width, uint32_t grid_height,
  int64_t x, int64_t y, uint32_t width, uint32_t height, const std::vector<int8_t> & patch)
{
  if (grid.size() != static_cast<std::size_t>(grid_width) * grid_height ||
    patch.size() != static_cast<std::size_t>(width) * height ||
    x < 0 || y < 0 ||
    x + static_cast<int64_t>(width) > static_cast<int64_t>(grid_width) ||
    y + static_cast<int64_t>(height) > static_cast<int64_t>(grid_height))
  {
    return false;
  }
  for (uint32_t row = 0; row < height; ++row) {
    const auto from = patch.begin() + static_cast<std::ptrdiff_t>(row) * width;
    const auto to = grid.begin() +
      static_cast<std::ptrdiff_t>((static_cast<std::size_t>(y) + row) * grid_width +
      static_cast<std::size_t>(x));
    std::copy(from, from + width, to);
  }
  return true;
}

std::vector<uint8_t> zlib_compress(const std::vector<uint8_t> & data)
{
  uLongf size = compressBound(static_cast<uLong>(data.size()));
  std::vector<uint8_t> out(size);
  if (compress2(out.data(), &size, data.data(), static_cast<uLong>(data.size()),
    Z_DEFAULT_COMPRESSION) != Z_OK)
  {
    return {};
  }
  out.resize(size);
  return out;
}

std::optional<std::vector<uint8_t>> zlib_decompress(
  const std::vector<uint8_t> & data, std::size_t size)
{
  std::vector<uint8_t> out(size);
  uLongf out_size = static_cast<uLongf>(size);
  // With room for exactly `size` bytes, longer data fails (Z_BUF_ERROR) and
  // shorter data comes back short.
  if (uncompress(out.data(), &out_size, data.data(), static_cast<uLong>(data.size())) != Z_OK ||
    out_size != size)
  {
    return std::nullopt;
  }
  return out;
}

}  // namespace rover_monitor::ego
