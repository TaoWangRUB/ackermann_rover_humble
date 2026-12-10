// Lane matching with a search as wide as the uncertainty of the position the
// stack has (lane_marking_localizer). No ROS graph; unit tested in
// test/test_lane_acquire.cpp, measured on synthetic views in
// test/study_lane_start.cpp (numbers in openspec add-marker-free-course-start,
// design.md).
//
// Rule: the matcher's seeds cover the current uncertainty.
//  - Tracking (no uncertainty known, or sigma along and across <=
//    tracking_sigma_xy_m and sigma yaw <= tracking_sigma_yaw_rad): one fit
//    from the prior, match_to_map as before, then the cost profile below.
//  - Acquisition otherwise. Window: +-window_sigmas sigma per direction in
//    the rover frame (along, across, yaw), at most max_xy_m / max_yaw_rad.
//    (1) Coarse score on a grid over the window (steps inside the fine
//        matcher's basin, measured): for each candidate pose, how well a
//        thinned set of the points lies on painted lines of their own colour
//        (DistanceField lookups, kernel 1 - (d / score_tolerance_m)^2).
//    (2) The local maxima with at least min_score_ratio of the best score,
//        best first, up to max_refine, are each refined with the matcher
//        (start = the candidate; prior and correction relative to the prior;
//        refine_rounds rounds). A solution outside the window (plus one grid
//        step) is dropped.
//    (3) Refined solutions that pass (matched fraction >=
//        min_matched_fraction, >= min_points inliers) are clustered: two
//        whose difference their covariances explain (chi-square, 3 dof, 99 %)
//        are one solution; its representative is a converged fit, then the
//        lower mean chi-square. Best = highest matched fraction, then lowest
//        RMS; ties go to the solution nearest the prior.
//    Uniqueness: another solution whose matched fraction is within
//    second_fraction of the best's is an ambiguity. If it differs from the
//    best by more than ambiguous_across_m across (the best's heading) or
//    ambiguous_yaw_rad in yaw and the poses between the two are not on one
//    ridge (on_one_ridge): no pose (acquire = ambiguous). Otherwise the best
//    is published with its covariance inflated by d d^T (d = the
//    difference), so that it covers both.
//    Cost profile (profile_rule, both branches): along the weakest direction
//    of the covariance (yaw at 1 m per rad), steps of the nominal size or
//    half the fit's sigma there, the robust cost of the points relative to
//    the fit; the variance in that direction becomes the second moment of
//    exp(-delta cost / (2 cov_scale)) (a side ends where the exponent passes
//    profile_stop_exponent or the pose leaves the searched box) when that
//    exceeds the fit's by profile_widen_ratio. A quadratic valley reproduces
//    the fit's own variance; a second minimum close by or a stretch flatter
//    than the local covariance says widens it. Skipped when the fit's
//    variance there already exceeds a flat profile's (nominal step x
//    profile_max_steps)^2 / 3.
//    Support (support_min_points / support_share, both branches, before the
//    ridge term and the profile): the reported covariance comes from the
//    fit's information without the m points (m = max(support_min_points,
//    support_share x matched)) that carry the most information in its
//    weakest direction (yaw at 1 m per rad); the weakest direction of the
//    information without them is taken once more and the m chosen again for
//    it (m points left out in all). The pose is unchanged. Real frames
//    (design.md): one far point on an arc chord, a few cm off the paint as
//    laid, carried 93 % of the along information of a fit 10 cm off at a
//    sigma of 4 cm; along needs several points that agree.
//    tracking_first: tracking whenever the uncertainty is within the
//    tracking sigmas, and the search when that fit is not valid.
//    Range (fit_max_x_m, both branches): points farther ahead of base_link
//    than this are left out of the search and the fit. Real frames
//    (design.md): beyond it the detections are a few cm off the paint as
//    laid (4 to 6 cm sigma at the far edge) and on arc chords; five such
//    points made a converged wrong fit 0.38 m along win over the right one.
// A heading error near 180 deg cannot be told from lines on a symmetric
// two-lane road; the window never exceeds max_yaw_rad.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "course_map/lane_marking.hpp"

namespace course_map
{
namespace lane
{

// Distance from a course-frame point to the nearest painted line of each
// paint, on a raster (1 cm cells, distances up to max_m in mm).
class DistanceField
{
public:
  void build(const std::vector<Segment> & segments, double cell_m = 0.01, double max_m = 0.25);
  bool empty() const {return nx_ == 0;}
  double max_distance() const {return max_m_;}
  // Distance to the nearest line of `paint` (max_distance() when farther or
  // off the raster).
  double distance(double x, double y, uint8_t paint) const
  {
    const int cx = static_cast<int>((x - x0_) * inv_cell_);
    const int cy = static_cast<int>((y - y0_) * inv_cell_);
    if (x < x0_ || y < y0_ || cx >= nx_ || cy >= ny_ || paint >= kPaintCount) {
      return max_m_;
    }
    return 0.001 * mm_[paint][static_cast<std::size_t>(cy) * nx_ + cx];
  }

private:
  double x0_{0.0};
  double y0_{0.0};
  double cell_{0.01};
  double inv_cell_{100.0};
  double max_m_{0.25};
  int nx_{0};
  int ny_{0};
  std::vector<uint8_t> mm_[kPaintCount];
};

// Standard deviations of the position the stack has, in the rover frame.
struct Uncertainty
{
  bool known{false};
  double along{0.0};
  double across{0.0};
  double yaw{0.0};
};

struct AcquireParams
{
  // Below these the single fit (tracking); measured: through the search
  // already from 0.02 m / 1 deg (fewer false results, design.md).
  double tracking_sigma_xy_m{0.02};
  double tracking_sigma_yaw_rad{1.0 * M_PI / 180.0};
  double window_sigmas{2.5};
  double max_xy_m{0.5};
  double max_yaw_rad{25.0 * M_PI / 180.0};
  // Grid steps: a candidate lies within half a step of the truth, inside the
  // fine matcher's basin (measured, design.md).
  double step_along_m{0.10};
  double step_across_m{0.06};
  double step_yaw_rad{3.0 * M_PI / 180.0};
  double score_tolerance_m{0.05};
  std::size_t score_points{80};      // thinned points for the coarse score
  double min_score_ratio{0.5};       // local maxima at least this share of the best score
  int max_refine{24};
  int refine_rounds{15};             // Gauss-Newton rounds of a refinement
  double min_matched_fraction{0.6};  // inliers / points
  std::size_t min_points{40};        // inliers
  double same_chi2{11.345};          // 3 dof, 99 %
  double second_fraction{0.10};
  double ambiguous_across_m{0.10};
  double ambiguous_yaw_rad{3.0 * M_PI / 180.0};
  double ridge_tolerance_m{0.025};   // a point is on a line (ridge test)
  // Cost profile along the weakest direction of the fit's covariance (both
  // branches): kProfileMoment widens the variance in that direction to the
  // second moment of exp(-delta cost / (2 cov_scale)) around the fit (best
  // calibrated on the study, design.md); kProfileReach to reach^2 /
  // same_chi2 with reach = how far delta cost / cov_scale stays <= same_chi2.
  int profile_rule{2};
  double profile_step_m{0.02};       // nominal step (smaller when the fit's sigma is: sigma / 2)
  double profile_step_yaw_rad{0.5 * M_PI / 180.0};
  int profile_max_steps{40};         // reach of a side: profile_max_steps nominal steps
  double profile_stop_exponent{12.5};   // moment: a side ends where delta cost / (2 cov_scale) passes this
  double profile_widen_ratio{1.2};   // widen only when the profile's variance exceeds the fit's by this
  // Support (see above): m = max(support_min_points, support_share x
  // matched); 0 and 0: off.
  std::size_t support_min_points{0};
  double support_share{0.0};
  // Tracking whenever the uncertainty is within the tracking sigmas, then the
  // search when the tracking fit is not valid (false: the branch by the
  // uncertainty alone).
  bool tracking_first{false};
  // Points beyond this forward distance (base_link x, m) are not used (0 = all).
  double fit_max_x_m{0.0};
};

constexpr int kProfileOff = 0;
constexpr int kProfileReach = 1;
constexpr int kProfileMoment = 2;

struct LocateResult
{
  bool acquisition{false};
  MatchResult fit;                   // valid = a pose to publish (fit.pose, fit.cov)
  std::string acquire;               // acquisition: ok, ambiguous, no_fit; tracking: empty
  bool ambiguous{false};
  bool ridge{false};                 // a second solution far away on the same ridge widened the covariance
  int profile_steps{0};              // how far the cost profile went (steps)
  bool profile_widened{false};
  double profile_lambda{0.0};        // the fit's variance in the weakest direction (m^2, yaw at 1 m/rad)
  double profile_var{0.0};           // the profile's variance in that direction (0: not run)
  std::size_t support_left_out{0};   // support: points left out of the reported covariance
  double support_top_share{0.0};     // their share of the points' information in the fit's weakest direction
  double support_sigma_ratio{1.0};   // sigma in the fit's weakest direction: without them / with them
  bool tracking_failed{false};       // tracking_first: the tracking fit was not valid, the search ran
  std::size_t candidates{0};         // grid poses scored
  std::size_t seeds{0};              // local maxima kept
  std::size_t refined{0};            // fits run
  std::size_t solutions{0};          // distinct solutions that pass
  double best_fraction{0.0};
  double second_fraction{-1.0};      // -1: no second solution
  Pose2 second_pose;                 // the second solution (when there is one)
  double window_along{0.0};
  double window_across{0.0};
  double window_yaw{0.0};
};

// True when the share of points on lines stays within `drop` of the worse
// end at the poses between a and b (one ridge, not two places).
bool on_one_ridge(
  const std::vector<FloorPoint> & points, const DistanceField & field, const Pose2 & a, const Pose2 & b,
  double tol_m, double drop);

// Support: the covariance of `fit` (a fit of match_to_map at fit.pose) from
// its information without the m points that carry the most information in
// the weakest direction (chosen twice: for the fit's weakest direction, then
// for the weakest direction without them), times fit.cov_scale. m = 0: the
// fit's own covariance.
struct SupportResult
{
  std::array<double, 9> cov{};
  std::size_t matched{0};            // points within the gate at fit.pose
  std::size_t left_out{0};
  double top_share{0.0};             // share of the points' information in the fit's weakest direction
  double sigma_ratio{1.0};           // sigma in the fit's weakest direction: cov / fit.cov
};
SupportResult support_covariance(
  const std::vector<FloorPoint> & points, const LineMap & map, const MatchParams & match, const MatchResult & fit,
  std::size_t m);

// m of the support rule for a fit with `matched` points.
std::size_t support_count(const AcquireParams & params, std::size_t matched);

// A seed of the search: a local maximum of the coarse score (diagnosis).
struct SearchSeed
{
  Pose2 pose;
  float score{0.0f};
};

// points: the floor points (base_link) without the occluded ones (those
// beyond params.fit_max_x_m are left out here); prior: the
// pose the stack has at the image stamp (course frame); u: its uncertainty.
// refined_out / seeds_out (diagnosis): every refined fit / the seeds, best
// score first (the i-th refined fit started from the i-th seed).
LocateResult locate(
  const std::vector<FloorPoint> & points, const LineMap & map, const DistanceField & field,
  const Pose2 & prior, const Uncertainty & u, const MatchParams & match, const AcquireParams & params,
  std::vector<MatchResult> * refined_out = nullptr, std::vector<SearchSeed> * seeds_out = nullptr);

}  // namespace lane
}  // namespace course_map
