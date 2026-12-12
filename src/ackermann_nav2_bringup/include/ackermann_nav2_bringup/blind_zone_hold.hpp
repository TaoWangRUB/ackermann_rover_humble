// The blind-zone hold: bearings of an object that was seen close in front of the depth camera and
// then went blind are kept as blocked at the range they were last seen at, until the camera shows
// the space again. No ROS dependencies: the node (blind_zone_hold_node.hpp), the unit tests and the
// replay of recorded scans use the same class.
//
// Why: the depth camera sees nothing nearer than its least distance (the simulated D435i 0.30 m
// along its axis, where its rays read -inf; the real D435i about 0.13-0.15 m at 640x480, where the
// scan reads NaN). Nav2's obstacle layer and the collision monitor drop NaN and -inf rays: they
// neither mark nor clear. A walker that crossed the lane 0.30 m before the camera (simulator,
// 2026-12-11, crossing_box_nearside) moved on inside that zone; the costmap cells it had left
// were cleared by rays that passed beside it, its new place was never marked, and the rover drove
// off and passed it at 2.7 cm.
//
// The rule, per scan (one ray = one bearing of the scan):
//   - a ray is valid when finite and within [range_min, range_max]; free when +inf or beyond
//     range_max; blind otherwise (NaN, -inf, below range_min);
//   - a run starts on a ray that turns blind in this scan, whose last valid reading was nearer
//     than near_distance_m along the camera's axis (range * cos(bearing): the camera's least
//     distance is a depth, not a range) and at most start_window_s before;
//   - a run follows the object: a blind ray within join_gap_deg of a held ray joins it when it
//     turned blind no earlier than start_window_s before the run started; it takes the held range
//     of that neighbour (its own last reading was what lay behind the object);
//   - a ray that was blind already before that never joins (the natural NaN regions of a real
//     camera are not swallowed), and a ray never starts a run while it stays blind;
//   - a held ray is released as soon as it reads valid or free again (the camera cannot see
//     through the object); a run without rays is over;
//   - every ray of a run older than hold_timeout_s is released at once (reported, so the node can
//     warn with the bearings and the time).
// The output is one range per ray: the held range, or NaN.
#ifndef ACKERMANN_NAV2_BRINGUP__BLIND_ZONE_HOLD_HPP_
#define ACKERMANN_NAV2_BRINGUP__BLIND_ZONE_HOLD_HPP_

#include <cstddef>
#include <limits>
#include <vector>

namespace ackermann_nav2_bringup
{

struct BlindZoneHoldParams
{
  bool enabled{true};
  /// A run starts only on a ray last seen nearer than this along the camera's axis (m).
  double near_distance_m{0.40};
  /// Longest time from the last valid reading to the first blind one for a start, and how much
  /// earlier than a run's start a joining ray may have turned blind (s).
  double start_window_s{0.20};
  /// A blind ray joins a run when a held ray lies at most this far away in bearing (deg).
  double join_gap_deg{0.5};
  /// A run is released after this time even when its rays stay blind (s).
  double hold_timeout_s{30.0};
};

/// The geometry of a scan (sensor_msgs/LaserScan without the ROS types).
struct ScanGeometry
{
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{std::numeric_limits<double>::infinity()};
};

/// A group of neighbouring rays (indices first..last, both included), for reports.
struct HeldGroup
{
  std::size_t first{0};
  std::size_t last{0};
  double bearing_min_deg{0.0};
  double bearing_max_deg{0.0};
  double range_min_m{0.0};          ///< smallest held range in the group
  double range_max_m{0.0};          ///< largest held range in the group
  double run_start_s{0.0};          ///< stamp of the earliest start among its rays
  std::size_t rays{0};              ///< rays of the group held (or released)
};

struct BlindZoneHoldResult
{
  /// One entry per input ray: the held range or NaN.
  std::vector<float> held;
  std::size_t held_count{0};
  std::size_t started{0};           ///< rays that started a run in this scan
  std::size_t joined{0};            ///< rays that joined a run in this scan
  std::size_t released_by_view{0};  ///< held rays released because they read valid or free
  std::vector<HeldGroup> started_groups;    ///< groups that contain a ray that started now
  std::vector<HeldGroup> timed_out_groups;  ///< groups released by hold_timeout_s now
  bool reset{false};                ///< the state was reset before this scan (geometry or time)
};

class BlindZoneHold
{
public:
  explicit BlindZoneHold(const BlindZoneHoldParams & params = BlindZoneHoldParams());

  const BlindZoneHoldParams & params() const {return params_;}
  /// New parameters; the held rays are dropped when the hold is switched off.
  void setParams(const BlindZoneHoldParams & params);

  /// One scan with its stamp (s). Stamps going back by more than 1 s, or a scan of another size
  /// or geometry, reset the state (simulator restart, another camera mode).
  BlindZoneHoldResult update(
    double stamp_s, const std::vector<float> & ranges, const ScanGeometry & geometry);

  /// Groups of the rays held now.
  std::vector<HeldGroup> heldGroups() const;

  void reset();

private:
  enum class Reading {kValid, kFree, kBlind};

  struct Ray
  {
    // Last valid reading (range and its stamp); none yet: -inf stamp.
    double last_valid_range{std::numeric_limits<double>::quiet_NaN()};
    double last_valid_s{-std::numeric_limits<double>::infinity()};
    // Stamp of the scan in which the ray turned blind; -inf while it has never been seen
    // otherwise (blind since before anything is known). Unused while not blind.
    double blind_since_s{-std::numeric_limits<double>::infinity()};
    bool blind{false};
    bool held{false};
    // Released by the timeout and blind since: joins no run until it reads valid or free.
    bool timed_out{false};
    double held_range{std::numeric_limits<double>::quiet_NaN()};
    double run_start_s{0.0};
  };

  Reading classify(float r, const ScanGeometry & g) const;
  double bearing(std::size_t i) const;
  std::vector<HeldGroup> groups(const std::vector<bool> & member) const;
  std::size_t gapRays() const;

  BlindZoneHoldParams params_;
  ScanGeometry geometry_;
  std::vector<Ray> rays_;
  bool have_scan_{false};
  double last_stamp_s_{0.0};
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__BLIND_ZONE_HOLD_HPP_
