#pragma once

// Mean brightness of an image from a sparse grid of pixels.
//
// The D435i colour camera runs at fixed exposure, so the mean of its picture
// works as a light meter: about 0.3 in a dark room, about 26 with the room
// light on (640x480 rgb8, measured on the rover). The readiness verdict uses
// it to refuse arming in the dark, where the tracking camera loses its pose.
//
// The probe runs on a loaded Jetson, so this reads one pixel per
// stride x stride block straight from the message buffer: no copy and no
// colour conversion. A 640x480 frame at stride 16 costs 1200 pixel reads.
//
// No ROS dependencies, so it runs in a plain unit test.

#include <cstddef>
#include <cstdint>
#include <string>

namespace rover_monitor
{

// Layout of the 8-bit encodings the cameras really send: rgb8 (D435i and L515
// colour, Gazebo camera) and mono8 (T265 fisheye). The bgr and alpha variants
// cost nothing extra. `bytes_per_pixel` is 0 for everything else.
struct BrightnessLayout
{
  uint32_t bytes_per_pixel{0};   // 0: encoding not handled
  uint32_t colour_channels{0};   // leading bytes of a pixel that carry brightness
};

inline BrightnessLayout brightness_layout(const std::string & encoding)
{
  if (encoding == "rgb8" || encoding == "bgr8") {
    return {3, 3};
  }
  if (encoding == "mono8" || encoding == "8UC1") {
    return {1, 1};
  }
  if (encoding == "rgba8" || encoding == "bgra8") {
    return {4, 3};  // the fourth byte is alpha, not light
  }
  return {};
}

// Mean of the colour bytes (0..255) over every `stride`-th pixel in both
// directions, starting in the middle of the first block. Returns -1 when the
// encoding is not handled or the buffer does not match width, height and step.
inline float sparse_mean_brightness(
  const uint8_t * data, size_t data_size, uint32_t width, uint32_t height,
  uint32_t step, const std::string & encoding, uint32_t stride = 16)
{
  const BrightnessLayout layout = brightness_layout(encoding);
  if (layout.bytes_per_pixel == 0 || data == nullptr || width == 0 || height == 0 ||
    stride == 0)
  {
    return -1.0f;
  }
  // A row must hold `width` pixels and the buffer `height` rows; a message
  // that lies about its size must not make this read past the buffer.
  const uint64_t row_bytes = static_cast<uint64_t>(width) * layout.bytes_per_pixel;
  if (step < row_bytes || static_cast<uint64_t>(step) * height > data_size) {
    return -1.0f;
  }

  // 64-bit counters: a large stride must not wrap around and loop forever.
  const uint64_t first = stride / 2;
  uint64_t sum = 0;
  uint64_t samples = 0;
  for (uint64_t y = first < height ? first : 0; y < height; y += stride) {
    const uint8_t * row = data + static_cast<size_t>(y) * step;
    for (uint64_t x = first < width ? first : 0; x < width; x += stride) {
      const uint8_t * pixel = row + static_cast<size_t>(x) * layout.bytes_per_pixel;
      for (uint32_t c = 0; c < layout.colour_channels; ++c) {
        sum += pixel[c];
      }
      ++samples;
    }
  }
  if (samples == 0) {
    return -1.0f;
  }
  return static_cast<float>(
    static_cast<double>(sum) / static_cast<double>(samples * layout.colour_channels));
}

}  // namespace rover_monitor
