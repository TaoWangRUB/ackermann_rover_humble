#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rover_monitor/image_brightness.hpp"

using rover_monitor::brightness_layout;
using rover_monitor::sparse_mean_brightness;

namespace
{

// The D435i colour stream on the rover.
constexpr uint32_t kWidth = 640;
constexpr uint32_t kHeight = 480;

std::vector<uint8_t> image(uint32_t width, uint32_t height, uint32_t bytes_per_pixel, uint8_t value)
{
  return std::vector<uint8_t>(static_cast<size_t>(width) * height * bytes_per_pixel, value);
}

float mean_of(
  const std::vector<uint8_t> & data, uint32_t width, uint32_t height, uint32_t bytes_per_pixel,
  const std::string & encoding, uint32_t stride = 16)
{
  return sparse_mean_brightness(
    data.data(), data.size(), width, height, width * bytes_per_pixel, encoding, stride);
}

}  // namespace

TEST(ImageBrightness, UniformRgb8ImageGivesItsValue)
{
  EXPECT_FLOAT_EQ(mean_of(image(kWidth, kHeight, 3, 26), kWidth, kHeight, 3, "rgb8"), 26.0f);
  EXPECT_FLOAT_EQ(mean_of(image(kWidth, kHeight, 3, 0), kWidth, kHeight, 3, "rgb8"), 0.0f);
  EXPECT_FLOAT_EQ(mean_of(image(kWidth, kHeight, 3, 255), kWidth, kHeight, 3, "rgb8"), 255.0f);
}

TEST(ImageBrightness, Rgb8AveragesTheThreeChannels)
{
  auto data = image(kWidth, kHeight, 3, 0);
  for (size_t i = 0; i < data.size(); i += 3) {
    data[i] = 30;      // R
    data[i + 1] = 60;  // G
    data[i + 2] = 90;  // B
  }
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 3, "rgb8"), 60.0f);
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 3, "bgr8"), 60.0f);
}

TEST(ImageBrightness, Mono8)
{
  EXPECT_FLOAT_EQ(mean_of(image(848, 800, 1, 77), 848, 800, 1, "mono8"), 77.0f);
  EXPECT_FLOAT_EQ(mean_of(image(848, 800, 1, 77), 848, 800, 1, "8UC1"), 77.0f);
}

TEST(ImageBrightness, AlphaChannelIsNotLight)
{
  auto data = image(kWidth, kHeight, 4, 0);
  for (size_t i = 0; i < data.size(); i += 4) {
    data[i] = data[i + 1] = data[i + 2] = 10;
    data[i + 3] = 255;  // opaque
  }
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 4, "rgba8"), 10.0f);
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 4, "bgra8"), 10.0f);
}

TEST(ImageBrightness, SamplesTheMiddleOfEveryBlock)
{
  // Only the pixels the sampler reads are lit: x and y at 8, 24, 40, ...
  auto data = image(kWidth, kHeight, 3, 0);
  int lit = 0;
  for (uint32_t y = 8; y < kHeight; y += 16) {
    for (uint32_t x = 8; x < kWidth; x += 16) {
      const size_t at = (static_cast<size_t>(y) * kWidth + x) * 3;
      data[at] = data[at + 1] = data[at + 2] = 200;
      ++lit;
    }
  }
  EXPECT_EQ(lit, 40 * 30);  // 1200 pixel reads for a 640x480 frame
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 3, "rgb8"), 200.0f);

  // And the opposite: lit everywhere except where the sampler reads.
  for (auto & byte : data) {
    byte = byte == 200 ? 0 : 200;
  }
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 3, "rgb8"), 0.0f);
}

TEST(ImageBrightness, HalfDarkHalfBright)
{
  auto data = image(kWidth, kHeight, 3, 0);
  for (uint32_t y = kHeight / 2; y < kHeight; ++y) {
    for (uint32_t x = 0; x < kWidth * 3; ++x) {
      data[static_cast<size_t>(y) * kWidth * 3 + x] = 100;
    }
  }
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 3, "rgb8"), 50.0f);
}

TEST(ImageBrightness, RowPaddingIsSkipped)
{
  // step is larger than width * 3: the padding bytes hold 255 and must not
  // be read as pixels.
  const uint32_t width = 64;
  const uint32_t height = 48;
  const uint32_t step = width * 3 + 16;
  std::vector<uint8_t> data(static_cast<size_t>(step) * height, 255);
  for (uint32_t y = 0; y < height; ++y) {
    for (uint32_t x = 0; x < width * 3; ++x) {
      data[static_cast<size_t>(y) * step + x] = 40;
    }
  }
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), width, height, step, "rgb8"), 40.0f);
}

TEST(ImageBrightness, ImageSmallerThanOneBlockIsStillMeasured)
{
  EXPECT_FLOAT_EQ(mean_of(image(4, 4, 3, 90), 4, 4, 3, "rgb8"), 90.0f);
  EXPECT_FLOAT_EQ(mean_of(image(1, 1, 1, 12), 1, 1, 1, "mono8"), 12.0f);
}

TEST(ImageBrightness, UnhandledEncodingIsNotMeasured)
{
  const auto data = image(kWidth, kHeight, 2, 128);
  for (const char * encoding :
    {"16UC1", "mono16", "yuv422", "yuv422_yuy2", "bayer_rggb8", "32FC1", "rgb16", "", "RGB8"})
  {
    EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 2, encoding), -1.0f) << encoding;
    EXPECT_EQ(brightness_layout(encoding).bytes_per_pixel, 0u) << encoding;
  }
}

TEST(ImageBrightness, BufferThatDoesNotMatchTheHeaderIsNotMeasured)
{
  const auto data = image(kWidth, kHeight, 3, 50);
  // Shorter than height * step says.
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size() - 1, kWidth, kHeight, kWidth * 3, "rgb8"),
    -1.0f);
  // step too small for the width.
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), kWidth, kHeight, kWidth * 3 - 1, "rgb8"),
    -1.0f);
  // Empty image, no data, no stride.
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), 0, kHeight, kWidth * 3, "rgb8"), -1.0f);
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), kWidth, 0, kWidth * 3, "rgb8"), -1.0f);
  EXPECT_FLOAT_EQ(sparse_mean_brightness(nullptr, 0, kWidth, kHeight, kWidth * 3, "rgb8"), -1.0f);
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), kWidth, kHeight, kWidth * 3, "rgb8", 0),
    -1.0f);
}

TEST(ImageBrightness, HugeHeaderValuesDoNotOverflow)
{
  // width * height * 3 wraps a 32-bit product; the check must still refuse.
  const auto data = image(16, 16, 3, 50);
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), 0x80000000u, 0x80000000u, 48, "rgb8"),
    -1.0f);
  EXPECT_FLOAT_EQ(
    sparse_mean_brightness(data.data(), data.size(), 16, 0xFFFFFFFFu, 48, "rgb8"), -1.0f);
}

TEST(ImageBrightness, HugeStrideReadsOnePixel)
{
  auto data = image(kWidth, kHeight, 3, 0);
  data[0] = data[1] = data[2] = 30;  // the pixel a stride beyond the image falls back to
  EXPECT_FLOAT_EQ(mean_of(data, kWidth, kHeight, 3, "rgb8", 0xFFFFFFFFu), 30.0f);
}
