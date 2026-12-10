// Painted lane markings seen by a camera, put on the floor and matched
// against the course's painted lines: the core of lane_marking_localizer.
// No ROS graph (message structs only for the map), so every rule is unit
// tested on its own (test/test_lane_marking.cpp).
//
//  1. Camera model: pinhole with plumb_bob distortion, mounted on base_link
//     (rotation and translation of the optical frame in base_link). A pixel's
//     ray meets the floor plane z = floor_z of base_link.
//  2. Detection (LaneDetector): only the rows whose floor lies within range
//     of the camera; a pixel counts when it is brighter than its
//     surroundings (white top-hat on the HSV brightness V, kernel wider than
//     a line appears) and its colour is one of the paints (white, yellow,
//     red; HSV limits). Pixels of one paint next to each other along an
//     image row, and down an image column, form runs. A run that crosses its
//     line (at most max_run_m long on the floor: 1.5 times the widest paint)
//     has its centre, weighted by the top-hat, on the line's centre line;
//     longer runs lie along their line and are left out, so every line is
//     seen across by rows, by columns or both. The run centres are thinned
//     on the floor: one point (their weighted centroid) per cell of cell_m
//     and paint, so a cell border through a line does not move the point
//     off the line's centre.
//     Each point carries the covariance of its floor position for a pixel
//     error of sigma_pixel_px (small across a line seen along the view,
//     large along the view at range).
//     Points whose sight line crosses an outline that stands up from the
//     floor (marker plates, objects, walls of the semantic map) are left out
//     (occluded_points): they are that object seen as if it were floor.
//  3. Matching (match_to_map): first position = the pose the stack has at the
//     image stamp. Each point goes to the nearest map segment of its own
//     paint within gate_m; the residual is the distance to the infinite line
//     through that segment (so the ends of dashes do not pull along the
//     lane). Gauss-Newton over (x, y, yaw) with Huber weights, re-matching
//     each round. Covariance from the information matrix plus a weak prior
//     on the first position, so the direction along a straight gets a large
//     variance instead of an infinite one. Valid only with enough inliers
//     (points within inlier_k sigma of their line), a small RMS residual of
//     the inliers and a correction within limits.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <visualization_msgs/msg/marker_array.hpp>

namespace course_map
{
namespace lane
{

enum Paint : uint8_t {kWhite = 0, kYellow = 1, kRed = 2, kPaintCount = 3};

const char * paint_name(uint8_t paint);

// Pinhole camera on base_link. R (row-major) and t: the optical frame in
// base_link, p_base = R * p_optical + t (the TF base_link -> optical frame).
struct CameraModel
{
  int width{0};
  int height{0};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  // plumb_bob k1, k2, p1, p2, k3 (missing values are 0). Empty = none.
  std::vector<double> distortion;
  std::array<double, 9> R{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
  std::array<double, 3> t{{0, 0, 0}};
};

// Ray direction of pixel (u, v) in base_link (not normalised). Pixel
// coordinates as in sensor_msgs/CameraInfo: pixel index u has its centre at u.
std::array<double, 3> pixel_ray(const CameraModel & cam, double u, double v);

// Floor point (base_link x, y) of pixel (u, v) on the plane z = floor_z.
// False when the ray does not go down to the floor in front of the camera.
bool floor_point(const CameraModel & cam, double u, double v, double floor_z, double & x, double & y);

struct DetectionParams
{
  double floor_z{-0.0385};       // base_link z of the floor (minus the wheel radius)
  double max_range_m{2.2};       // floor distance ahead of the camera
  int tophat_kernel_px{31};      // square, wider than the widest line appears
  int tophat_min{20};            // V above its surroundings (0..255)
  // HSV limits, OpenCV 8-bit (H 0..180, S and V 0..255).
  // White paint blended with the floor keeps S <= ~12; the trailing edges of
  // far yellow dashes reach S 30..50 at V 120 and were read as white.
  int white_s_max{30};
  int white_v_min{120};
  int yellow_h_min{15};
  int yellow_h_max{35};
  int yellow_s_min{90};
  int yellow_v_min{90};
  int red_h_low_max{8};          // red: H <= this or H >= red_h_high_min
  int red_h_high_min{172};
  int red_s_min{90};
  int red_v_min{70};
  double max_run_m{0.06};        // a run longer than this on the floor runs along its line
  double cell_m{0.03};           // thinning cell on the floor
  int min_pixels_per_cell{2};
  double sigma_pixel_px{1.0};    // pixel error of a point (its covariance)
};

// One detected point on the floor in base_link.
struct FloorPoint
{
  float x{0.0f};
  float y{0.0f};
  uint8_t paint{kWhite};
  uint16_t pixels{0};
  // covariance of (x, y) for a pixel error of sigma_pixel_px
  float cxx{0.0f};
  float cxy{0.0f};
  float cyy{0.0f};
};

class LaneDetector
{
public:
  // Builds the per-pixel floor table. False (and not ready) when no pixel of
  // the image sees the floor within range.
  bool configure(const CameraModel & cam, const DetectionParams & params);
  bool ready() const {return ready_;}
  const CameraModel & camera() const {return cam_;}
  const DetectionParams & params() const {return params_;}
  int first_row() const {return row0_;}   // first image row with floor in range

  // 8-bit RGB (BGR when bgr), row stride `step` bytes, of the configured size.
  std::vector<FloorPoint> detect(const uint8_t * rgb, std::size_t step, bool bgr = false);

private:
  CameraModel cam_;
  DetectionParams params_;
  bool ready_{false};
  int row0_{0};
  int rows_{0};
  // Per pixel of rows row0_ .. height-1: floor x, y and cell index (-1 = out of range).
  std::vector<float> fx_;
  std::vector<float> fy_;
  std::vector<int32_t> cell_;
  double x0_{0.0};
  double y0_{0.0};
  int nx_{0};
  int ny_{0};
  // Accumulators per cell and paint, and the cells touched in this frame.
  // Weighted sums of the run centres that fall into one cell (weight = the
  // run's top-hat sum), and the number of pixels.
  struct Acc
  {
    float sx, sy, su, sv, sw;
    uint32_t n;
  };
  std::vector<Acc> acc_;
  std::vector<int32_t> touched_;
  // Column runs in progress (one per image column).
  std::vector<int8_t> col_paint_;
  std::vector<int> col_v0_;
  std::vector<float> col_w_;
  std::vector<float> col_wv_;
  std::vector<uint32_t> col_n_;
};

// Map line segment in the course frame.
struct Segment
{
  double ax{0.0};
  double ay{0.0};
  double bx{0.0};
  double by{0.0};
  uint8_t paint{kWhite};
};

// Painted segments with a grid for nearest-segment queries.
class LineMap
{
public:
  void set(std::vector<Segment> segments, double max_gate_m, double cell_m = 0.25);
  bool empty() const {return segments_.empty();}
  std::size_t size() const {return segments_.size();}
  const std::vector<Segment> & segments() const {return segments_;}
  // Nearest segment of `paint` within gate_m (distance to the segment):
  // index or -1; *dist = that distance.
  int nearest(double x, double y, uint8_t paint, double gate_m, double * dist) const;

private:
  std::vector<Segment> segments_;
  double cell_{0.25};
  double gate_max_{0.3};
  double x0_{0.0};
  double y0_{0.0};
  int nx_{0};
  int ny_{0};
  std::vector<std::vector<int32_t>> cells_;
};

// Reference colour of each paint (0xRRGGBB) for the map's lines.
struct MapPaints
{
  std::array<int64_t, kPaintCount> rgb{{0xEBEBE6, 0xEBBE1E, 0xD72D28}};
  double max_rgb_distance{60.0};   // a line further than this from every paint is left out
};

// The painted lines (kinds "line" and "stop_line") of a semantic map
// (course_map/semantic_markers.hpp) as segments, each with the paint whose
// reference colour is nearest. Markers in another frame than frame_id are
// left out. *skipped counts lines whose colour matches no paint.
std::vector<Segment> segments_from_semantic_map(
  const visualization_msgs::msg::MarkerArray & map, const std::string & frame_id,
  const MapPaints & paints, std::size_t * skipped = nullptr);

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

// Outlines that stand up from the floor in the semantic map (kinds "marker"
// for the marker plates, "obstacle" for pillars and crates, "floor" for the
// hall's walls), as segments in the course frame. Whatever the camera sees
// of them below the horizon looks like floor further away (a marker plate's
// white margin turned into "white line" points up to a metre beyond it).
std::vector<Segment> occluders_from_semantic_map(
  const visualization_msgs::msg::MarkerArray & map, const std::string & frame_id);

// Per point: 1 when the sight line from the camera (camera_x, camera_y in
// base_link, on the floor) to the point crosses an occluder (top view, at
// `pose` = base_link in the course frame): the pixel shows that object (or
// lies behind it), not the floor. Objects are taken as reaching above the
// camera, which hides a little more floor behind a marker plate than it does.
// A point within margin_m of an occluder counts as occluded too (the blurred
// foot of a wall or crate).
std::vector<uint8_t> occluded_points(
  const std::vector<FloorPoint> & points, const std::vector<Segment> & occluders, const Pose2 & pose,
  double camera_x, double camera_y, double margin_m = 0.05);

struct MatchParams
{
  double gate_m{0.12};
  double huber_k{2.0};             // in units of a point's sigma
  double inlier_k{3.0};            // an inlier is within this many sigma of its line
  int max_rounds{5};
  double sigma_floor_m{0.005};     // paint and model error added to every point
  double prior_sigma_xy_m{0.5};    // weak prior on the first position
  double prior_sigma_yaw_rad{0.1745};
  std::size_t min_points{20};      // inliers
  double min_matched_fraction{0.3};   // inliers of all points
  double max_rms_m{0.025};         // of the inliers' residuals
  double max_correction_m{0.15};
  double max_correction_yaw_rad{0.1047};
  double covariance_scale{1.0};    // the points are not independent
};

struct MatchResult
{
  bool valid{false};
  std::string reason;              // why not valid (empty when valid)
  Pose2 pose;                      // base_link in the course frame
  std::array<double, 9> cov{};     // (x, y, yaw), row-major
  std::size_t points{0};
  std::size_t matched{0};          // within the gate of a line of their paint
  std::size_t inliers{0};          // of those, within inlier_k sigma
  std::array<std::size_t, kPaintCount> matched_by_paint{};
  double rms_m{0.0};               // RMS of the inliers' residuals
  int rounds{0};
  bool converged{false};           // the last step was below 0.1 mm and 0.0006 deg
  double mean_chi2{0.0};           // robust chi-square per matched point at the solution
  double cov_scale{1.0};           // factor on the inverse information in cov (red * covariance_scale)
  double dx{0.0};                  // pose - initial, course frame
  double dy{0.0};
  double dyaw{0.0};
  std::vector<uint8_t> is_matched; // per point, last round
};

MatchResult match_to_map(
  const std::vector<FloorPoint> & points, const LineMap & map, const Pose2 & initial,
  const MatchParams & params);

// The same fit started at `start` (a seed of the search, lane_acquire) while
// the weak prior, the correction (dx, dy, dyaw) and its limits stay relative
// to `initial` (the position the stack has). match_to_map(p, m, a, P) is
// match_to_map_from(p, m, a, a, P).
MatchResult match_to_map_from(
  const std::vector<FloorPoint> & points, const LineMap & map, const Pose2 & start, const Pose2 & initial,
  const MatchParams & params);

}  // namespace lane
}  // namespace course_map
