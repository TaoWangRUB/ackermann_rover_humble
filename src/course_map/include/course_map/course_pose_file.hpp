// The remembered course position (course_localizer pose_file): written when
// the position is confirmed and the rover stands still, read at the next
// start. A small YAML file of key: value lines; no ROS dependencies (unit
// tested in test/test_course_position_tracker.cpp).
//
//   format: 1
//   course: "hall"
//   map_hash: "<16 hex digits>"     # the lane map the node held (lane_map_hash)
//   x: ..  y: ..  yaw_deg: ..       # base in the course frame
//   sigma_along_m: ..  sigma_across_m: ..  sigma_yaw_deg: ..
//   wall_time: "2026-12-09T21:00:00Z"
//
// Valid when it parses (every key, finite numbers, sigmas >= 0), its format
// is this one, and course name and map hash match the node's.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "course_map/course_map_filter.hpp"

namespace course_map
{

constexpr int kPoseFileFormat = 1;

struct RememberedPose
{
  int format{kPoseFileFormat};
  std::string course;
  std::string map_hash;
  double x{0.0};
  double y{0.0};
  double yaw_deg{0.0};
  double sigma_along_m{0.0};
  double sigma_across_m{0.0};
  double sigma_yaw_deg{0.0};
  std::string wall_time;
};

// Atomic: written to a temporary file beside it, then renamed over it (the
// directory is created when missing). False with *error on failure.
bool write_pose_file(const std::string & path, const RememberedPose & pose, std::string * error = nullptr);

// False with *error saying why when the file is missing, does not parse, or
// belongs to another course or lane map.
bool read_pose_file(
  const std::string & path, const std::string & course, const std::string & map_hash, RememberedPose & out,
  std::string * error = nullptr);

// The prior a remembered pose gives: base in the course frame and its
// covariance (course frame) from the file's sigmas along / across its
// heading, each at least min_sigma_xy_m / min_sigma_yaw_rad.
void remembered_prior(
  const RememberedPose & pose, double min_sigma_xy_m, double min_sigma_yaw_rad, Transform2 & base, Mat3 & cov);

// FNV-1a (64 bit) of the semantic map parameters course_localizer holds
// (course_map/semantic_markers.hpp), numbers at fixed precision; 16 hex digits.
std::string lane_map_hash(
  const std::vector<std::string> & kinds, const std::vector<std::string> & labels,
  const std::vector<int64_t> & rgb, const std::vector<double> & widths,
  const std::vector<int64_t> & point_counts, const std::vector<double> & xy);

// Now as UTC, ISO 8601 (seconds).
std::string utc_now_iso8601();

}  // namespace course_map
