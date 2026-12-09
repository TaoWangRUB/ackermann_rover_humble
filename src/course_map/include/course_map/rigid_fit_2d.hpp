// 2D rigid fit (x, y, yaw) of the course frame to RTAB-Map's map frame from
// marker positions. No ROS dependencies, so the rules are unit tested on
// their own (test/test_rigid_fit_2d.cpp).
#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace course_map
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

// One marker that is both in the course file and among RTAB-Map's landmarks.
struct Correspondence
{
  int id{0};
  Point2 course;  // known position in the course frame
  Point2 map;     // landmark position RTAB-Map reports in its map frame
};

// A landmark as RTAB-Map reports it: marker id (> 0) and position in map.
struct Landmark
{
  int id{0};
  Point2 map;
};

// Pairs the landmarks with the known course positions (sorted by id). Ids
// that are not in the course file go to *unknown (if given) and are not used.
std::vector<Correspondence> match_known(
  const std::map<int, Point2> & known, const std::vector<Landmark> & landmarks,
  std::vector<int> * unknown = nullptr);

// p_course = R(yaw) * p_map + (x, y): the pose of the map frame in the
// course frame, i.e. the TF transform course -> map.
struct Transform2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  Point2 apply(const Point2 & p) const;
};

struct FitOptions
{
  std::size_t min_markers{2};
  double min_baseline_m{0.5};
  double max_rms_m{0.03};
  double inlier_threshold_m{0.10};
};

struct FitResult
{
  bool valid{false};
  Transform2 transform;
  std::vector<int> used_ids;      // markers the transform rests on
  std::vector<int> rejected_ids;  // known markers left out as outliers
  double rms_m{0.0};              // RMS of the 2D position errors of used_ids
  double max_error_m{0.0};
  double baseline_m{0.0};         // largest course distance between used markers
  std::string reason;             // why the fit is not valid (empty when valid)
};

// Least-squares rigid fit over all given points (no outlier handling).
// Needs at least two points that are not on top of each other.
Transform2 fit_least_squares(const std::vector<Correspondence> & points);

// The fit the localiser uses:
//  1. every pair of markers whose course distance is at least min_baseline_m
//     proposes a transform; the markers that agree with it (error <=
//     inlier_threshold_m) are refitted by least squares;
//  2. while such a set fails the RMS check, its worst marker is dropped and
//     the rest refitted (a marker a few cm off must not sink accurate ones);
//  3. the best proposal wins: one that passes the checks below before one
//     that does not, then more markers, then lower RMS. A marker reported
//     under a wrong id or far off is left out. Markers with a common bias
//     that agree with each other can still win by number: Marker/MaxRange
//     keeps such markers out of RTAB-Map's landmarks in the first place;
//  4. valid only with at least min_markers markers, a baseline of at least
//     min_baseline_m and an RMS error of at most max_rms_m.
FitResult fit_course_to_map(const std::vector<Correspondence> & points, const FitOptions & options);

}  // namespace course_map
