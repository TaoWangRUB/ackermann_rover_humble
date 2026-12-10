// Marker-free start study (openspec add-marker-free-course-start, D7.3 and
// D7.4), without ROS and without the simulator: synthetic camera views
// (lane_synth.hpp) of the hall course, the real search (lane_acquire.hpp)
// and the real tracker (course_position_tracker.hpp).
//
//   study_lane_start noise   <dir>                 noise model check
//   study_lane_start basin   <dir>                 the fine matcher's basin
//   study_lane_start acquire <dir> [draws] [k v]   D7.3 table (+ calibration)
//   study_lane_start replay  <dir> <case> [k v]    D7.4 (main, remembered,
//                                                  carried_cross, carried_straight, all)
//   study_lane_start case    <dir> <id> <window> <draw> [k v]   one acquire case
//   study_lane_start at      <dir> x y yaw_deg prior_along prior_across prior_yaw_deg sig_along sig_across
//                            sig_yaw_deg views [k v]   one search at a true pose (a simulator frame)
//   study_lane_start diag    <dir> <place> <views> <prior_along_m> [k v]
//                                                  where a view's along information comes from
//   study_lane_start real      <dir> <rec> [k v]   real frames (lane node frame dump) replayed through
//                                                  the search and the tracker; check against the session
//   study_lane_start realgrid  <dir> <rec> [k v]   the bench: 45 start errors on one recording
//   study_lane_start realframe <dir> <rec> <frame> logged|replay [k v]   one real frame in detail
//   study_lane_start realcal   <dir> <rec[,rec..]> [k v]   every real frame with the logged prior: |error| /
//                                                  sigma before (support, range limit off) / after (k v)
//                            (k v also: err_along, err_across, err_yaw_deg: start error; REAL_TRACE=1)
// k v: search settings (rule 0 off / 1 reach / 2 moment, track_xy, track_yaw,
// widen_ratio, ... see acquire_params()). REPLAY_TRACE=1: every lane pose.
//
// <dir>: the output of study_lane_start_prep.py (course_localizer.yaml,
// poses.txt, places.txt, route_*.txt). Built with the tests, not run by them.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "course_map/course_map_filter.hpp"
#include "course_map/course_pose_file.hpp"
#include "course_map/course_position_tracker.hpp"
#include "course_map/lane_acquire.hpp"
#include "course_map/lane_marking.hpp"
#include "course_map/semantic_markers.hpp"
#include "lane_synth.hpp"
#include "realsense_camera_bringup/odom_drift.hpp"

using namespace course_map;        // NOLINT
using namespace course_map::lane;  // NOLINT

namespace
{

constexpr double kDeg = M_PI / 180.0;

struct TruePose
{
  std::string id, kind;
  Pose2 pose;
  std::string piece;
};

struct Course
{
  LineMap map;
  DistanceField field;
  std::vector<Segment> lines;       // the matcher's map (semantic map)
  std::vector<Segment> paint;       // the paint as laid (lane map), for the views
  std::vector<Segment> occluders;
  std::vector<TruePose> poses;
  std::map<std::string, Pose2> places;
};

Course load(const std::string & dir)
{
  Course c;
  auto p = lane_synth::semantic_params(dir + "/course_localizer.yaml");
  visualization_msgs::msg::MarkerArray markers;
  std::string error;
  if (!semantic_markers(p, "course", markers, &error)) {
    std::fprintf(stderr, "semantic map: %s\n", error.c_str());
    std::exit(1);
  }
  c.lines = segments_from_semantic_map(markers, "course", MapPaints{});
  c.occluders = occluders_from_semantic_map(markers, "course");
  c.paint = lane_synth::read_paint(dir + "/paint.txt");
  if (c.paint.empty()) {
    std::fprintf(stderr, "no paint.txt in %s (run study_lane_start_prep.py)\n", dir.c_str());
    std::exit(1);
  }
  if (const char * m = std::getenv("STUDY_MAP"); m != nullptr && std::string(m) == "paint") {
    c.lines = c.paint;   // experiment: the matcher gets the paint as laid
  }
  c.map.set(c.lines, 0.3);
  const auto t0 = std::chrono::steady_clock::now();
  c.field.build(c.lines);
  const auto t1 = std::chrono::steady_clock::now();
  std::printf("map: %zu painted segments (paint as laid: %zu), %zu occluder segments; distance field %.0f ms\n",
    c.lines.size(), c.paint.size(), c.occluders.size(), std::chrono::duration<double, std::milli>(t1 - t0).count());
  std::ifstream f(dir + "/poses.txt");
  TruePose tp;
  while (f >> tp.id >> tp.kind >> tp.pose.x >> tp.pose.y >> tp.pose.yaw >> tp.piece) {
    c.poses.push_back(tp);
  }
  std::ifstream g(dir + "/places.txt");
  std::string name;
  Pose2 q;
  while (g >> name >> q.x >> q.y >> q.yaw) {
    c.places[name] = q;
  }
  return c;
}

Pose2 offset(const Pose2 & p, double along, double across, double dyaw)
{
  return {p.x + std::cos(p.yaw) * along - std::sin(p.yaw) * across,
    p.y + std::sin(p.yaw) * along + std::cos(p.yaw) * across, p.yaw + dyaw};
}

// error of got against truth, along / across truth's heading
void errors(const Pose2 & got, const Pose2 & truth, double & along, double & across, double & dyaw)
{
  const double dx = got.x - truth.x, dy = got.y - truth.y;
  along = std::cos(truth.yaw) * dx + std::sin(truth.yaw) * dy;
  across = -std::sin(truth.yaw) * dx + std::cos(truth.yaw) * dy;
  dyaw = std::remainder(got.yaw - truth.yaw, 2 * M_PI);
}

void sigmas3(const std::array<double, 9> & P, double heading, double & sa, double & sc, double & sy)
{
  const double c = std::cos(heading), s = std::sin(heading);
  sa = std::sqrt(std::max(0.0, c * c * P[0] + 2 * c * s * P[1] + s * s * P[4]));
  sc = std::sqrt(std::max(0.0, s * s * P[0] - 2 * c * s * P[1] + c * c * P[4]));
  sy = std::sqrt(std::max(0.0, P[8]));
}

double pct(std::vector<double> v, double q)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  const std::size_t i = std::min(v.size() - 1, static_cast<std::size_t>(std::floor(q * (v.size() - 1) + 0.5)));
  return v[i];
}

uint32_t seed_of(const std::string & s, uint32_t salt)
{
  uint32_t h = 2166136261u ^ salt;
  for (const char ch : s) {
    h = (h ^ static_cast<uint8_t>(ch)) * 16777619u;
  }
  return h;
}

std::vector<FloorPoint> not_occluded(
  const std::vector<FloorPoint> & pts, const Course & c, const Pose2 & prior, double cam_x, double cam_y)
{
  const auto occ = occluded_points(pts, c.occluders, prior, cam_x, cam_y, 0.05);
  std::vector<FloorPoint> used;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    if (!occ[i]) {
      used.push_back(pts[i]);
    }
  }
  return used;
}

// --- noise -------------------------------------------------------------------

int run_noise(const Course & c)
{
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  std::vector<double> all, near, mid, far;
  std::vector<double> counts;
  for (const auto & tp : c.poses) {
    std::mt19937 rng(seed_of(tp.id, 1));
    std::vector<double> e;
    std::size_t n = 0;
    const auto pts = vm.view(tp.pose, rng, lane_synth::NoiseModel{}, &n, &e);
    counts.push_back(static_cast<double>(n));
    all.insert(all.end(), e.begin(), e.end());
  }
  std::printf("noise over %zu views: %zu line points, |error| median %.4f m, 95 %% %.4f m, > 5 cm %.2f %%; "
    "line points per view median %.0f, 5 %% %.0f, min %.0f\n", c.poses.size(), all.size(), pct(all, 0.5),
    pct(all, 0.95), 100.0 * std::count_if(all.begin(), all.end(), [](double v) {return v > 0.05;}) /
    std::max<std::size_t>(1, all.size()), pct(counts, 0.5), pct(counts, 0.05), pct(counts, 0.0));
  return 0;
}

// --- basin -------------------------------------------------------------------

int run_basin(const Course & c)
{
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  MatchParams mp;
  mp.max_correction_m = 1.0;
  mp.max_correction_yaw_rad = 40 * kDeg;
  struct Off {const char * axis; double v;};
  std::vector<Off> offs;
  for (double a : {0.05, 0.10, 0.15, 0.20, 0.30}) {offs.push_back({"along", a}); offs.push_back({"along", -a});}
  for (double a : {0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15}) {
    offs.push_back({"across", a});
    offs.push_back({"across", -a});
  }
  for (double a : {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0}) {offs.push_back({"yaw", a}); offs.push_back({"yaw", -a});}
  std::map<std::string, std::pair<int, int>> conv;   // key -> (converged, total)
  std::vector<double> ref_across, ref_yaw;
  // corners of grid cells: half steps in all three at once
  struct Step {double a, c, y;};
  const std::vector<Step> steps = {{0.10, 0.06, 3.0}, {0.10, 0.08, 3.0}, {0.10, 0.06, 4.0}, {0.15, 0.08, 4.0},
    {0.20, 0.10, 5.0}};
  for (const auto & tp : c.poses) {
    std::mt19937 rng(seed_of(tp.id, 1));
    std::size_t n = 0;
    const auto pts = vm.view(tp.pose, rng, lane_synth::NoiseModel{}, &n);
    if (n < 40) {
      continue;
    }
    // The fit from the true pose: where the matcher's basin leads; a start
    // converged when it reaches the same pose (5 mm across, 0.2 deg; along
    // 2 cm or within its own sigma).
    const auto ref = match_to_map(not_occluded(pts, c, tp.pose, 0.198, 0.018), c.map, tp.pose, mp);
    {
      double al, ac, dy;
      errors(ref.pose, tp.pose, al, ac, dy);
      ref_across.push_back(std::abs(ac));
      ref_yaw.push_back(std::abs(dy) / kDeg);
    }
    auto test = [&](const Pose2 & start, const std::string & key) {
        const auto used = not_occluded(pts, c, start, 0.198, 0.018);
        const auto r = match_to_map(used, c.map, start, mp);
        double al, ac, dy, sa, sc, sy;
        errors(r.pose, ref.pose, al, ac, dy);
        sigmas3(r.cov, ref.pose.yaw, sa, sc, sy);
        const bool ok = r.matched >= 3 && std::abs(ac) <= std::max(0.005, sc) &&
          std::abs(dy) <= std::max(0.2 * kDeg, sy) && std::abs(al) <= std::max(0.02, sa);
        if (!ok && std::getenv("BASIN_DEBUG") != nullptr && key.find('[') == std::string::npos &&
          (key == "yaw +1.00" || key == "across +0.02" || key == "yaw -1.00"))
        {
          std::printf("  miss %s at %s %s (%.2f, %.2f, %.0f): vs ref along %.3f across %.4f yaw %.2f; sig %.3f %.4f "
            "%.2f; matched %zu inl %zu of %zu, ref inl %zu, rounds %d\n", key.c_str(), tp.kind.c_str(),
            tp.id.c_str(), tp.pose.x, tp.pose.y, tp.pose.yaw / kDeg, al, ac, dy / kDeg, sa, sc, sy / kDeg, r.matched,
            r.inliers, r.points, ref.inliers, r.rounds);
        }
        auto & e = conv[key];
        e.first += ok ? 1 : 0;
        e.second += 1;
      };
    for (const auto & o : offs) {
      const Pose2 start = std::string(o.axis) == "along" ? offset(tp.pose, o.v, 0, 0) :
        std::string(o.axis) == "across" ? offset(tp.pose, 0, o.v, 0) : offset(tp.pose, 0, 0, o.v * kDeg);
      char key[64];
      std::snprintf(key, sizeof(key), "%s %+.2f", o.axis, o.v);
      test(start, key);
      std::snprintf(key, sizeof(key), "%s %+.2f [%s]", o.axis, o.v, tp.kind.c_str());
      test(start, key);
    }
    for (const auto & st : steps) {
      for (int sa : {-1, 1}) {
        for (int sc : {-1, 1}) {
          for (int sy : {-1, 1}) {
            char key[96];
            std::snprintf(key, sizeof(key), "corner step %.2f/%.2f/%.0f", st.a, st.c, st.y);
            test(offset(tp.pose, sa * st.a / 2, sc * st.c / 2, sy * st.y / 2 * kDeg), key);
          }
        }
      }
    }
  }
  std::printf("fit from the true pose: across error median %.4f 95 %% %.4f max %.4f m, yaw median %.3f 95 %% %.3f "
    "max %.3f deg\n", pct(ref_across, 0.5), pct(ref_across, 0.95), pct(ref_across, 1.0), pct(ref_yaw, 0.5),
    pct(ref_yaw, 0.95), pct(ref_yaw, 1.0));
  for (const auto & [k, v] : conv) {
    if (k.find('[') == std::string::npos) {
      std::printf("basin %-28s converged %5.1f %% (%d of %d)\n", k.c_str(), 100.0 * v.first / v.second, v.first,
        v.second);
    }
  }
  for (const auto & [k, v] : conv) {
    if (k.find('[') != std::string::npos && v.first < v.second) {
      std::printf("  by kind %-36s %5.1f %% (%d of %d)\n", k.c_str(), 100.0 * v.first / v.second, v.first,
        v.second);
    }
  }
  return 0;
}

// --- acquire (D7.3) ------------------------------------------------------------

struct Window {double a, c, y;};

// Tracker settings of the replay (key value pairs as below).
double g_same_view_xy_m = TrackerOptions{}.same_view_xy_m;
double g_same_view_yaw_rad = TrackerOptions{}.same_view_yaw_rad;
// Replay variant: an image at standstill repeats the noise of the first
// image there (the same view, the same detection errors) instead of new
// independent noise.
bool g_frozen_standing = false;
// Losing support on a streak and the widening on it (F11): key streak (0 =
// off), key widen (0 = off, else the start sigmas).
std::size_t g_support_streak = TrackerOptions{}.support_streak;
bool g_widen = true;
// carried (b): standing at the end of its drive (key carried_end_s), long
// enough for the low-support timeout to be seen.
double g_carried_end_s = 3.0;

// key value pairs (argv[first..]) into the search settings
AcquireParams acquire_params(int argc, char ** argv, int first)
{
  AcquireParams ap;
  for (int i = first; i + 1 < argc; i += 2) {
    const std::string k = argv[i];
    const double v = std::atof(argv[i + 1]);
    if (k == "step_along") {ap.step_along_m = v;}
    if (k == "step_across") {ap.step_across_m = v;}
    if (k == "step_yaw") {ap.step_yaw_rad = v * kDeg;}
    if (k == "tol") {ap.score_tolerance_m = v;}
    if (k == "refine") {ap.max_refine = static_cast<int>(v);}
    if (k == "score_points") {ap.score_points = static_cast<std::size_t>(v);}
    if (k == "ratio") {ap.min_score_ratio = v;}
    if (k == "rounds") {ap.refine_rounds = static_cast<int>(v);}
    if (k == "rule") {ap.profile_rule = static_cast<int>(v);}
    if (k == "widen_ratio") {ap.profile_widen_ratio = v;}
    if (k == "profile_steps") {ap.profile_max_steps = static_cast<int>(v);}
    if (k == "track_xy") {ap.tracking_sigma_xy_m = v;}
    if (k == "track_yaw") {ap.tracking_sigma_yaw_rad = v * kDeg;}
    if (k == "same_view_xy") {g_same_view_xy_m = v;}
    if (k == "same_view_yaw") {g_same_view_yaw_rad = v * kDeg;}
    if (k == "frozen_standing") {g_frozen_standing = v != 0.0;}
    if (k == "streak") {g_support_streak = static_cast<std::size_t>(v);}
    if (k == "widen") {g_widen = v != 0.0;}
    if (k == "carried_end_s") {g_carried_end_s = v;}
    if (k == "support_min") {ap.support_min_points = static_cast<std::size_t>(v);}
    if (k == "support_share") {ap.support_share = v;}
    if (k == "tracking_first") {ap.tracking_first = v != 0.0;}
    if (k == "fit_max_x") {ap.fit_max_x_m = v;}
  }
  std::printf("settings: profile rule %d (0 off, 1 reach, 2 moment), widen ratio %.2f, tracking below "
    "%.3f m / %.2f deg\n", ap.profile_rule, ap.profile_widen_ratio, ap.tracking_sigma_xy_m,
    ap.tracking_sigma_yaw_rad / kDeg);
  std::printf("support: m = max(%zu, %.3f x matched) (0, 0: off); tracking first %d; fit range %.2f m ahead of "
    "base_link (0 = all)\n", ap.support_min_points, ap.support_share, ap.tracking_first ? 1 : 0, ap.fit_max_x_m);
  std::printf("tracker (replay): same view within %.3f m / %.2f deg (0 = off); noise at standstill %s; support "
    "streak %zu (0 = off), widen on lost support %d\n", g_same_view_xy_m, g_same_view_yaw_rad / kDeg,
    g_frozen_standing ? "frozen (the first image's)" : "independent", g_support_streak, g_widen ? 1 : 0);
  return ap;
}

int run_acquire(const Course & c, int draws, const AcquireParams & ap, bool verbose)
{
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  const MatchParams mp;
  const std::vector<Window> windows = {{0.10, 0.08, 5.0}, {0.20, 0.15, 10.0}, {0.30, 0.25, 20.0}};
  const std::vector<std::string> kinds = {"start", "straight", "arc", "approach", "junction", "bays"};
  struct Stat
  {
    int n = 0, correct = 0, unresolved = 0, ambiguous = 0, falses = 0, other = 0, acq = 0;
    int other_said = 0;   // other, and its own sigmas say it is not that precise (2 sigma > 2 cm or 1 deg)
    int n40 = 0, correct40 = 0;
    int nref = 0, correct_ref = 0;   // where >= 40 points and the fit from the true pose is correct
    std::vector<double> along_ratio, along_abs, ms;
    // published results: |error| / own sigma per axis; beyond 3 sigma on any axis
    std::vector<double> r_along, r_across, r_yaw;
    int published = 0, beyond3 = 0, widened = 0;
  };
  std::map<std::pair<int, std::string>, Stat> st;
  std::vector<std::string> false_lines, miss_lines;
  for (const auto & tp : c.poses) {
    std::mt19937 rng(seed_of(tp.id, 1));
    std::size_t nline = 0;
    const auto pts = vm.view(tp.pose, rng, lane_synth::NoiseModel{}, &nline);
    // The matcher's own limit at this view: the fit from the true pose.
    bool ref_ok = false;
    {
      const auto ref = match_to_map(not_occluded(pts, c, tp.pose, 0.198, 0.018), c.map, tp.pose, mp);
      double al, ac, dy;
      errors(ref.pose, tp.pose, al, ac, dy);
      ref_ok = ref.valid && std::abs(ac) <= 0.02 && std::abs(dy) <= 1.0 * kDeg;
    }
    for (std::size_t w = 0; w < windows.size(); ++w) {
      const Window & W = windows[w];
      std::mt19937 drng(seed_of(tp.id, 100 + static_cast<uint32_t>(w)));
      std::uniform_real_distribution<double> u(-1.0, 1.0);
      for (int d = 0; d < draws; ++d) {
        const double ea = u(drng) * W.a, ec = u(drng) * W.c, ey = u(drng) * W.y * kDeg;
        const Pose2 prior = offset(tp.pose, ea, ec, ey);
        Uncertainty unc{true, W.a / ap.window_sigmas, W.c / ap.window_sigmas, W.y * kDeg / ap.window_sigmas};
        const auto used = not_occluded(pts, c, prior, 0.198, 0.018);
        const auto t0 = std::chrono::steady_clock::now();
        const auto res = locate(used, c.map, c.field, prior, unc, mp, ap);
        const auto t1 = std::chrono::steady_clock::now();
        for (const std::string & key : {tp.kind, std::string("all")}) {
          Stat & s = st[{static_cast<int>(w), key}];
          s.n++;
          s.acq += res.acquisition ? 1 : 0;
          s.ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
          const bool has40 = nline >= 40;
          s.n40 += has40 ? 1 : 0;
          s.nref += has40 && ref_ok ? 1 : 0;
          if (!res.fit.valid) {
            s.unresolved++;
            s.ambiguous += res.ambiguous ? 1 : 0;
            if (key == "all" && has40 && w == 1 && verbose) {
              char buf[300];
              std::snprintf(buf, sizeof(buf), "  unresolved w%zu %s %s (%.2f,%.2f,%.0f) err (%.3f,%.3f,%.1f) "
                "pts %zu used %zu: %s [%s cand %zu seeds %zu ref %zu sol %zu best %.2f second %.2f]", w,
                tp.kind.c_str(), tp.id.c_str(), tp.pose.x, tp.pose.y, tp.pose.yaw / kDeg, ea, ec, ey / kDeg, nline,
                used.size(), res.fit.reason.c_str(), res.acquire.c_str(), res.candidates, res.seeds, res.refined,
                res.solutions, res.best_fraction, res.second_fraction);
              miss_lines.push_back(buf);
            }
            continue;
          }
          double al, ac, dy, sa, sc, sy;
          errors(res.fit.pose, tp.pose, al, ac, dy);
          sigmas3(res.fit.cov, tp.pose.yaw, sa, sc, sy);
          s.published++;
          s.widened += res.profile_widened ? 1 : 0;
          s.r_along.push_back(std::abs(al) / std::max(1e-12, sa));
          s.r_across.push_back(std::abs(ac) / std::max(1e-12, sc));
          s.r_yaw.push_back(std::abs(dy) / std::max(1e-12, sy));
          s.beyond3 += (std::abs(al) > 3 * sa || std::abs(ac) > 3 * sc || std::abs(dy) > 3 * sy) ? 1 : 0;
          const bool correct = std::abs(ac) <= 0.02 && std::abs(dy) <= 1.0 * kDeg;
          const bool fls = (std::abs(al) > 4 * sa && std::abs(al) > 0.03) ||
            (std::abs(ac) > 4 * sc && std::abs(ac) > 0.03) || (std::abs(dy) > 4 * sy && std::abs(dy) > 2 * kDeg);
          if (correct && !fls) {
            s.correct++;
            s.correct40 += has40 ? 1 : 0;
            s.correct_ref += has40 && ref_ok ? 1 : 0;
          } else if (fls) {
            s.falses++;
          } else {
            s.other++;
            s.other_said += (2 * sc > 0.02 || 2 * sy > 1.0 * kDeg) ? 1 : 0;
          }
          if (has40 && !correct && key == "all" && w == 1 && verbose) {
            char buf[300];
            std::snprintf(buf, sizeof(buf), "  %s w%zu %s %s (%.2f,%.2f,%.0f) prior err (%.3f,%.3f,%.1f) -> err "
              "(%.3f,%.3f,%.2f) sig (%.3f,%.3f,%.2f) %s best %.2f second %.2f", fls ? "FALSE" : "imprecise", w,
              tp.kind.c_str(), tp.id.c_str(), tp.pose.x, tp.pose.y, tp.pose.yaw / kDeg, ea, ec, ey / kDeg, al, ac,
              dy / kDeg, sa, sc, sy / kDeg, res.acquire.c_str(), res.best_fraction, res.second_fraction);
            (fls ? false_lines : miss_lines).push_back(buf);
          }
          if (std::abs(ac) <= 0.02) {
            s.along_ratio.push_back(std::abs(al) / std::max(1e-9, sa));
            s.along_abs.push_back(std::abs(al));
          }
        }
      }
    }
  }
  std::printf("\nD7.3 acquisition on synthetic views: %zu true poses, %d draws per pose and window\n",
    c.poses.size(), draws);
  std::printf("window (along m, across m, yaw deg) | kind | n | acquisition | correct | unresolved (ambiguous) | "
    "false | other (of which its sigma says so) | correct where >= 40 pts | correct where also the fit from the truth is | |along err| p95 m | "
    "along err / sigma p95 | ms median / p95 / max\n");
  for (std::size_t w = 0; w < windows.size(); ++w) {
    for (const auto & k : [&]() {auto v = kinds; v.push_back("all"); return v;}()) {
      auto it = st.find({static_cast<int>(w), k});
      if (it == st.end()) {
        continue;
      }
      const Stat & s = it->second;
      auto P = [&s](int v) {return 100.0 * v / std::max(1, s.n);};
      std::printf("(%.2f, %.2f, %.0f) | %-8s | %5d | %5.1f %% | %5.1f %% | %5.1f %% (%4.1f %%) | %4.2f %% | "
        "%4.1f %% (%4.1f %%) | %6.2f %% (%d) | %6.2f %% (%d) | %.3f | %.2f | %.1f / %.1f / %.1f\n",
        windows[w].a, windows[w].c, windows[w].y, k.c_str(), s.n, P(s.acq), P(s.correct), P(s.unresolved),
        P(s.ambiguous), P(s.falses), P(s.other), P(s.other_said), 100.0 * s.correct40 / std::max(1, s.n40), s.n40,
        100.0 * s.correct_ref / std::max(1, s.nref), s.nref,
        pct(s.along_abs, 0.95), pct(s.along_ratio, 0.95), pct(s.ms, 0.5), pct(s.ms, 0.95), pct(s.ms, 1.0));
    }
  }
  std::printf("\ncalibration of the published results (all kinds): |error| / own sigma p95 and p99 per axis, share "
    "beyond 3 sigma on any axis, profile widened\n");
  std::printf("window | n | correct | unresolved | false | other | along p95 / p99 | across p95 / p99 | yaw p95 / p99 | "
    "> 3 sigma | widened | ms median / max\n");
  for (std::size_t w = 0; w < windows.size(); ++w) {
    auto it = st.find({static_cast<int>(w), std::string("all")});
    if (it == st.end()) {
      continue;
    }
    const Stat & s = it->second;
    auto P = [&s](int v) {return 100.0 * v / std::max(1, s.n);};
    std::printf("CAL (%.2f, %.2f, %.0f) | %d | %.1f %% | %.1f %% | %.2f %% | %.1f %% | %.2f / %.2f | %.2f / %.2f | "
      "%.2f / %.2f | %.2f %% | %.1f %% | %.2f / %.2f\n", windows[w].a, windows[w].c, windows[w].y, s.n, P(s.correct),
      P(s.unresolved), P(s.falses), P(s.other), pct(s.r_along, 0.95), pct(s.r_along, 0.99), pct(s.r_across, 0.95),
      pct(s.r_across, 0.99), pct(s.r_yaw, 0.95), pct(s.r_yaw, 0.99), 100.0 * s.beyond3 / std::max(1, s.published),
      100.0 * s.widened / std::max(1, s.published), pct(s.ms, 0.5), pct(s.ms, 1.0));
  }
  if (verbose) {
    std::printf("\nfalse (middle window): %zu\n", false_lines.size());
    for (const auto & l : false_lines) {
      std::printf("%s\n", l.c_str());
    }
    std::printf("\nnot correct where >= 40 points (middle window): %zu\n", miss_lines.size());
    for (std::size_t i = 0; i < miss_lines.size() && i < 80; ++i) {
      std::printf("%s\n", miss_lines[i].c_str());
    }
  }
  return 0;
}

// --- replay (D7.4) -------------------------------------------------------------

struct RoutePoint {double x, y, yaw; int stop;};

std::vector<RoutePoint> read_route(const std::string & path)
{
  std::vector<RoutePoint> r;
  std::ifstream f(path);
  RoutePoint p;
  while (f >> p.x >> p.y >> p.yaw >> p.stop) {
    r.push_back(p);
  }
  return r;
}

struct ReplayConfig
{
  std::string name;
  std::vector<RoutePoint> route;
  Pose2 prior;                 // base in course given to the tracker
  double sigma_xy{0.10};
  double sigma_yaw{10.0 * kDeg};
  Source source{Source::kPlace};
  double stand_s{3.0};         // standing before driving
  double stop_s{3.0};          // standing at every goal and at the end
  double speed{0.3};
  std::string pose_file;       // written when due (empty: off)
  AcquireParams ap;
};

struct ReplayOut
{
  bool confirmed_ever{false};
  double t_confirm{NAN}, d_confirm{NAN};
  int fallbacks{0};
  bool unknown_ever{false};
  double t_unknown{NAN};
  std::string unknown_detail;
  std::vector<double> e_across, e_along, e_yaw;   // after the first confirmation, 10 Hz
  std::vector<double> e_along_end;                // the same, standing at the end of the route
  int same_view{0};                               // lane poses fused as the same view again
  Pose2 end_estimate;
  RoverSigmas end_sigmas;
  Position end_position{Position::kUnknown};
  int frames{0}, acq_frames{0}, poses{0}, ambiguous{0}, no_fit{0};
  std::vector<double> ms_track, ms_acq;
  int files_written{0};
  // F7: lane frames with enough points for a fit (>= ap.min_points), in order:
  // accepted by the filter or not, and the position at that frame
  std::vector<int> enough_accepted;
  std::vector<int> enough_confirmed;
};

// Share of accepted frames over sliding windows of n frames with enough points.
struct ShareStats {int windows{0}; double min{NAN}, p5{NAN}, median{NAN}; int windows_confirmed{0};
  double min_confirmed{NAN}, max_confirmed{NAN};};
ShareStats accepted_share(const ReplayOut & o, std::size_t n)
{
  ShareStats r;
  std::vector<double> all, conf;
  for (std::size_t i = 0; i + n <= o.enough_accepted.size(); ++i) {
    int a = 0;
    for (std::size_t j = i; j < i + n; ++j) {
      a += o.enough_accepted[j];
    }
    const double share = static_cast<double>(a) / static_cast<double>(n);
    all.push_back(share);
    if (o.enough_confirmed[i + n - 1]) {
      conf.push_back(share);
    }
  }
  r.windows = static_cast<int>(all.size());
  r.windows_confirmed = static_cast<int>(conf.size());
  if (!all.empty()) {
    r.min = pct(all, 0.0);
    r.p5 = pct(all, 0.05);
    r.median = pct(all, 0.5);
  }
  if (!conf.empty()) {
    r.min_confirmed = pct(conf, 0.0);
    r.max_confirmed = pct(conf, 1.0);
  }
  return r;
}

ReplayOut replay(const Course & c, const ReplayConfig & cfg, bool log)
{
  ReplayOut out;
  const bool trace = log && std::getenv("REPLAY_TRACE") != nullptr;
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  const MatchParams mp;
  const AcquireParams & ap = cfg.ap;
  TrackerOptions to;
  to.filter.q_xy = 0.003 * 0.003;
  to.filter.q_yaw = std::pow(0.05 * kDeg, 2);
  to.filter.q_along_per_m = 0.02 * 0.02;
  to.filter.q_across_per_m = 0.01 * 0.01;
  to.filter.q_yaw_per_m = std::pow(0.3 * kDeg, 2);
  to.same_view_xy_m = g_same_view_xy_m;
  to.same_view_yaw_rad = g_same_view_yaw_rad;
  to.support_streak = g_support_streak;
  if (!g_widen) {   // else the node's: its start sigmas (0.10 m, 10 deg), whatever the prior's
    to.widen_sigma_xy_m = 0.0;
    to.widen_sigma_yaw_rad = 0.0;
  }
  CoursePositionTracker tr(to);
  realsense_camera_bringup::OdomDrift drift(1.02, 0.3 * kDeg);
  std::mt19937 rng(seed_of(cfg.name, 7));

  // Timeline of true poses: stand, drive (stopping at goals), stand.
  const double dt = 0.02;
  std::vector<double> cum(cfg.route.size(), 0.0);
  for (std::size_t i = 1; i < cfg.route.size(); ++i) {
    cum[i] = cum[i - 1] + std::hypot(cfg.route[i].x - cfg.route[i - 1].x, cfg.route[i].y - cfg.route[i - 1].y);
  }
  std::vector<double> stops;
  for (std::size_t i = 0; i < cfg.route.size(); ++i) {
    if (cfg.route[i].stop) {
      stops.push_back(cum[i]);
    }
  }
  auto pose_at = [&](double s) {
      auto it = std::upper_bound(cum.begin(), cum.end(), s);
      std::size_t i = it == cum.begin() ? 0 : static_cast<std::size_t>(it - cum.begin()) - 1;
      if (i + 1 >= cfg.route.size()) {
        const auto & p = cfg.route.back();
        return Pose2{p.x, p.y, p.yaw};
      }
      const double t = (s - cum[i]) / std::max(1e-9, cum[i + 1] - cum[i]);
      const auto & a = cfg.route[i], & b = cfg.route[i + 1];
      return Pose2{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y),
        a.yaw + t * std::remainder(b.yaw - a.yaw, 2 * M_PI)};
    };
  double s = 0.0, t = 0.0, wait = cfg.stand_s;
  std::size_t next_stop = 0;
  const double total = cum.back();
  int step = 0;
  bool done = false;
  double end_wait = -1.0;
  std::vector<realsense_camera_bringup::Planar> odo_hist;
  auto q_of = [](const realsense_camera_bringup::Planar & p) {return Transform2{p.x, p.y, p.yaw};};
  Position last_pos = Position::kUnknown;
  // start
  Pose2 truth = pose_at(0.0);
  auto q = q_of(drift.apply({truth.x, truth.y, truth.yaw}));
  {
    const Mat3 cov = cov_from_rover_sigmas(cfg.sigma_xy, cfg.sigma_xy, cfg.sigma_yaw, cfg.prior.yaw);
    tr.set_prior(Transform2{cfg.prior.x, cfg.prior.y, cfg.prior.yaw}, cov, q, 0.0, cfg.source);
    last_pos = tr.position();
  }
  // the last image's truth and noise state (frozen_standing)
  bool have_view_truth = false;
  Pose2 view_truth{};
  std::mt19937 view_rng = rng;
  // the newest /course_localizer/pose the lane node has
  bool have_pose_msg = false;
  RoverSigmas pose_msg_sig;
  while (!done) {
    // advance the truth
    if (wait > 0.0) {
      wait -= dt;
    } else if (s < total) {
      double ns = s + cfg.speed * dt;
      if (next_stop < stops.size() && ns >= stops[next_stop] && s < stops[next_stop] + 1e-9) {
        ns = stops[next_stop];
        ++next_stop;
        wait = cfg.stop_s;
      }
      s = std::min(ns, total);
      if (s >= total && wait <= 0.0) {
        wait = cfg.stop_s;
      }
    } else {
      if (end_wait < 0.0) {
        end_wait = cfg.stop_s;
      }
      end_wait -= dt;
      if (end_wait <= 0.0) {
        done = true;
      }
    }
    t += dt;
    ++step;
    truth = pose_at(s);
    q = q_of(drift.apply({truth.x, truth.y, truth.yaw}));
    // 10 Hz: odometry into the tracker, the pose message, errors
    if (step % 5 == 0) {
      tr.odometry(q, t);
      if (tr.known()) {
        have_pose_msg = true;
        pose_msg_sig = tr.sigmas();
      } else {
        have_pose_msg = false;
      }
      if (!cfg.pose_file.empty() && tr.pose_file_due(t)) {
        const Transform2 b = tr.base();
        const RoverSigmas sg = tr.sigmas();
        RememberedPose rp;
        rp.course = "hall";
        rp.map_hash = "study";
        rp.x = b.x;
        rp.y = b.y;
        rp.yaw_deg = b.yaw / kDeg;
        rp.sigma_along_m = sg.along;
        rp.sigma_across_m = sg.across;
        rp.sigma_yaw_deg = sg.yaw / kDeg;
        rp.wall_time = utc_now_iso8601();
        std::string err;
        if (write_pose_file(cfg.pose_file, rp, &err)) {
          out.files_written++;
        }
      }
      if (tr.confirmed() && !out.confirmed_ever) {
        out.confirmed_ever = true;
        out.t_confirm = t;
        out.d_confirm = drift.distance_m();
      }
      if (out.confirmed_ever && tr.known()) {
        double al, ac, dy;
        const Transform2 b = tr.base();
        errors(Pose2{b.x, b.y, b.yaw}, truth, al, ac, dy);
        out.e_across.push_back(std::abs(ac));
        out.e_along.push_back(std::abs(al));
        out.e_yaw.push_back(std::abs(dy) / kDeg);
        if (s >= total) {
          out.e_along_end.push_back(std::abs(al));
        }
      }
    }
    // 5 Hz: an image
    if (step % 10 == 0 && tr.known()) {
      const Transform2 st = tr.filter().state();
      const Transform2 pb = compose(st, q);
      const Pose2 prior{pb.x, pb.y, pb.yaw};
      const bool standing = have_view_truth && truth.x == view_truth.x && truth.y == view_truth.y &&
        truth.yaw == view_truth.yaw;
      std::vector<FloorPoint> pts;
      if (g_frozen_standing && standing) {
        auto r2 = view_rng;
        pts = vm.view(truth, r2, lane_synth::NoiseModel{});
      } else {
        view_rng = rng;
        view_truth = truth;
        have_view_truth = true;
        pts = vm.view(truth, rng, lane_synth::NoiseModel{});
      }
      const auto used = not_occluded(pts, c, prior, 0.198, 0.018);
      Uncertainty unc;
      if (have_pose_msg) {
        unc = Uncertainty{true, pose_msg_sig.along, pose_msg_sig.across, pose_msg_sig.yaw};
      }
      const auto t0 = std::chrono::steady_clock::now();
      const auto res = locate(used, c.map, c.field, prior, unc, mp, ap);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      out.frames++;
      (res.acquisition ? out.ms_acq : out.ms_track).push_back(ms);
      out.acq_frames += res.acquisition ? 1 : 0;
      out.ambiguous += res.ambiguous ? 1 : 0;
      out.no_fit += res.acquire == "no_fit" ? 1 : 0;
      bool accepted = false;
      if (res.fit.valid) {
        out.poses++;
        const auto & P = res.fit.cov;
        const Mat3 R{P[0], P[1], P[2], P[3], P[4], P[5], P[6], P[7], P[8]};
        accepted = tr.lane_pose(Transform2{res.fit.pose.x, res.fit.pose.y, res.fit.pose.yaw}, R, q, t).accepted;
      }
      if (used.size() >= ap.min_points) {
        out.enough_accepted.push_back(accepted ? 1 : 0);
        out.enough_confirmed.push_back(tr.confirmed() ? 1 : 0);
      }
      if (trace && res.fit.valid) {
        double al, ac, dy, sa, sc, sy, pal, pac, pdy;
        errors(res.fit.pose, truth, al, ac, dy);
        sigmas3(res.fit.cov, truth.yaw, sa, sc, sy);
        const Transform2 b = tr.base();
        errors(Pose2{b.x, b.y, b.yaw}, truth, pal, pac, pdy);
        const RoverSigmas ss = tr.sigmas();
        std::printf("      trace %s t %.1f s %.2f (%.2f,%.2f,%.0f) %s est err (%.3f,%.3f,%.2f) sig (%.3f,%.3f,%.2f) | lane %s err "
          "(%.3f,%.3f,%.2f) sig (%.3f,%.3f,%.2f) n %zu\n", accepted ? "acc" : "REJ", t, s, truth.x, truth.y, truth.yaw / kDeg,
          position_name(tr.position()), pal, pac, pdy / kDeg, ss.along, ss.across, ss.yaw / kDeg,
          res.acquisition ? "acq" : "trk", al, ac, dy / kDeg, sa, sc, sy / kDeg, used.size());
      }
      tr.lane_frame(res.fit.valid, res.ambiguous, t, used.size() >= ap.min_points);
      if (log && (res.acquisition || !res.fit.valid) && out.frames < 400) {
        double al, ac, dy;
        errors(prior, truth, al, ac, dy);
        std::printf("    t %.1f frame %s %s prior err (%.3f, %.3f, %.2f) sig (%.3f, %.3f, %.2f) -> %s%s\n", t,
          res.acquisition ? "acq" : "trk", res.acquire.c_str(), al, ac, dy / kDeg, unc.along, unc.across,
          unc.yaw / kDeg, res.fit.valid ? "pose" : "none ", res.fit.valid ? "" : (": " + res.fit.reason).c_str());
      }
    }
    if (tr.position() != last_pos) {
      if (last_pos == Position::kConfirmed) {
        out.fallbacks++;
      }
      if (tr.position() == Position::kUnknown && !out.unknown_ever) {
        out.unknown_ever = true;
        out.t_unknown = t;
        out.unknown_detail = tr.detail();
      }
      if (log) {
        const Transform2 b = tr.base();
        double al = 0, ac = 0, dy = 0;
        if (tr.known()) {
          errors(Pose2{b.x, b.y, b.yaw}, truth, al, ac, dy);
        }
        std::printf("  t %6.1f s, %5.2f m driven: %s -> %s (%s); error along %.3f across %.3f yaw %.2f deg\n", t,
          drift.distance_m(), position_name(last_pos), position_name(tr.position()), tr.detail().c_str(), al, ac,
          dy / kDeg);
      }
      last_pos = tr.position();
    }
  }
  out.end_position = tr.position();
  out.same_view = static_cast<int>(tr.lane_same_view());
  const Transform2 b = tr.base();
  out.end_estimate = Pose2{b.x, b.y, b.yaw};
  out.end_sigmas = tr.sigmas();
  if (log) {
    double al, ac, dy;
    errors(out.end_estimate, truth, al, ac, dy);
    std::printf("  end t %.1f s, %.2f m driven (odometry), true (%.3f, %.3f, %.2f deg), %s, estimate error along %.4f "
      "across %.4f yaw %.3f deg, sigmas %.3f / %.4f / %.2f deg; odometry error %.3f m %.2f deg\n", t,
      drift.distance_m(), truth.x, truth.y, truth.yaw / kDeg, position_name(out.end_position), al, ac, dy / kDeg,
      out.end_sigmas.along, out.end_sigmas.across, out.end_sigmas.yaw / kDeg,
      std::hypot(q.x - truth.x, q.y - truth.y), std::remainder(q.yaw - truth.yaw, 2 * M_PI) / kDeg);
  }
  return out;
}

void print_replay(const std::string & title, const ReplayOut & o)
{
  std::printf("%s: confirmed %s", title.c_str(), o.confirmed_ever ? "yes" : "never");
  if (o.confirmed_ever) {
    std::printf(" after %.1f s and %.2f m of driving", o.t_confirm, o.d_confirm);
  }
  std::printf("; fallbacks confirmed -> unconfirmed %d; unknown %s", o.fallbacks,
    o.unknown_ever ? ("at " + std::to_string(o.t_unknown) + " s (" + o.unknown_detail + ")").c_str() : "never");
  std::printf("; end %s\n", position_name(o.end_position));
  if (!o.e_across.empty()) {
    std::printf("  error after confirmation (%zu samples, 10 Hz): across 95 %% %.4f max %.4f m; along 95 %% %.4f "
      "max %.4f m; yaw 95 %% %.3f max %.3f deg\n", o.e_across.size(), pct(o.e_across, 0.95), pct(o.e_across, 1.0),
      pct(o.e_along, 0.95), pct(o.e_along, 1.0), pct(o.e_yaw, 0.95), pct(o.e_yaw, 1.0));
  }
  if (!o.e_along_end.empty()) {
    std::printf("  along standing at the end (%zu samples): 95 %% %.4f max %.4f m\n", o.e_along_end.size(),
      pct(o.e_along_end, 0.95), pct(o.e_along_end, 1.0));
  }
  std::printf("  lane frames %d (acquisition %d), poses %d (same view %d), ambiguous %d, no fit (acquisition) %d; "
    "ms tracking median %.2f max %.2f, acquisition median %.2f max %.2f; pose file writes %d\n", o.frames, o.acq_frames,
    o.poses, o.same_view, o.ambiguous, o.no_fit, pct(o.ms_track, 0.5), pct(o.ms_track, 1.0), pct(o.ms_acq, 0.5), pct(o.ms_acq, 1.0),
    o.files_written);
  const ShareStats sh = accepted_share(o, 20);
  std::printf("  F7 accepted share over windows of 20 frames with >= 40 points (%zu such frames): %d windows, min "
    "%.2f p5 %.2f median %.2f; windows ending confirmed %d, min %.2f max %.2f\n", o.enough_accepted.size(),
    sh.windows, sh.min, sh.p5, sh.median, sh.windows_confirmed, sh.min_confirmed, sh.max_confirmed);
}

int run_replay(const Course & c, const std::string & dir, const std::string & which, const AcquireParams & ap)
{
  const auto main_route = read_route(dir + "/route_main.txt");
  const auto back_route = read_route(dir + "/route_back.txt");
  const auto carried_route = read_route(dir + "/route_carried.txt");
  const Pose2 start = c.places.at("start");
  const std::string file = dir + "/remembered_pose.yaml";
  if (which == "main" || which == "all") {
    ReplayConfig cfg;
    cfg.ap = ap;
    cfg.name = "main";
    cfg.route = main_route;
    // the D7.4 start error: 0.10 m along, 0.08 m across, 8 deg
    cfg.prior = offset(start, 0.10, 0.08, 8.0 * kDeg);
    cfg.pose_file = file;
    std::remove(file.c_str());
    std::printf("\n== replay main: start -> goal_cross -> goal_east -> goal_bays, odometry drift 1.02 / 0.3 deg/m, "
      "no markers, prior = place start + (0.10 along, 0.08 across, 8 deg), sigmas 0.10 m / 10 deg\n");
    const auto o = replay(c, cfg, true);
    print_replay("main", o);
  }
  if (which == "remembered" || which == "all") {
    RememberedPose rp;
    std::string err;
    if (!read_pose_file(file, "hall", "study", rp, &err)) {
      std::printf("remembered: %s (run main first)\n", err.c_str());
      return 1;
    }
    ReplayConfig cfg;
    cfg.ap = ap;
    cfg.name = "remembered";
    cfg.route = back_route;
    cfg.prior = Pose2{rp.x, rp.y, rp.yaw_deg * kDeg};
    cfg.sigma_xy = std::max({rp.sigma_along_m, rp.sigma_across_m, 0.05});
    cfg.sigma_yaw = std::max(rp.sigma_yaw_deg, 3.0) * kDeg;
    cfg.source = Source::kRemembered;
    double al, ac, dy;
    errors(cfg.prior, Pose2{back_route.front().x, back_route.front().y, back_route.front().yaw}, al, ac, dy);
    std::printf("\n== replay remembered: the file of main (x %.3f y %.3f yaw %.2f deg, sigmas %.3f / %.4f / %.2f deg; "
      "error vs truth along %.3f across %.3f yaw %.2f deg), prior sigmas %.3f m / %.2f deg; drive goal_bays -> start\n",
      rp.x, rp.y, rp.yaw_deg, rp.sigma_along_m, rp.sigma_across_m, rp.sigma_yaw_deg, al, ac, dy / kDeg,
      cfg.sigma_xy, cfg.sigma_yaw / kDeg);
    const auto o = replay(c, cfg, true);
    print_replay("remembered", o);
  }
  if (which == "carried_cross" || which == "all") {
    ReplayConfig cfg;
    cfg.ap = ap;
    cfg.name = "carried_cross";
    cfg.route = main_route;
    cfg.prior = c.places.at("goal_cross");
    cfg.sigma_xy = 0.05;
    cfg.sigma_yaw = 3.0 * kDeg;
    cfg.source = Source::kRemembered;
    cfg.stand_s = 30.0;
    std::printf("\n== replay carried (a): the file says goal_cross, the rover stands at start (30 s), then drives "
      "start -> goal_cross -> ...\n");
    const auto o = replay(c, cfg, true);
    print_replay("carried_cross", o);
  }
  if (which == "carried_straight" || which == "all") {
    ReplayConfig cfg;
    cfg.ap = ap;
    cfg.name = "carried_straight";
    cfg.route = carried_route;
    cfg.prior = start;
    cfg.sigma_xy = 0.05;
    cfg.sigma_yaw = 3.0 * kDeg;
    cfg.source = Source::kRemembered;
    cfg.stand_s = 30.0;
    cfg.stop_s = g_carried_end_s;
    std::printf("\n== replay carried (b): the file says start (bottom straight, heading +x), the rover stands on the "
      "top straight's lane heading +x at (-2.30, 1.80) (30 s), then drives 4.2 m on into J2\n");
    const auto o = replay(c, cfg, true);
    print_replay("carried_straight", o);
  }
  return 0;
}


// --- one case of the acquire study, every refined seed ---------------------------

int run_case(const Course & c, const std::string & id, int w, int draw, const AcquireParams & ap)
{
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  const MatchParams mp;
  const std::vector<Window> windows = {{0.10, 0.08, 5.0}, {0.20, 0.15, 10.0}, {0.30, 0.25, 20.0}};
  for (const auto & tp : c.poses) {
    if (tp.id != id) {
      continue;
    }
    std::mt19937 rng(seed_of(tp.id, 1));
    std::size_t nline = 0;
    const auto pts = vm.view(tp.pose, rng, lane_synth::NoiseModel{}, &nline);
    const Window & W = windows[static_cast<std::size_t>(w)];
    std::mt19937 drng(seed_of(tp.id, 100 + static_cast<uint32_t>(w)));
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    Pose2 prior;
    double ea = 0, ec = 0, ey = 0;
    for (int d = 0; d <= draw; ++d) {
      ea = u(drng) * W.a;
      ec = u(drng) * W.c;
      ey = u(drng) * W.y * kDeg;
    }
    prior = offset(tp.pose, ea, ec, ey);
    Uncertainty unc{true, W.a / ap.window_sigmas, W.c / ap.window_sigmas, W.y * kDeg / ap.window_sigmas};
    const auto used = not_occluded(pts, c, prior, 0.198, 0.018);
    std::vector<MatchResult> refined;
    const auto res = locate(used, c.map, c.field, prior, unc, mp, ap, &refined);
    std::printf("%s %s (%.2f,%.2f,%.1f) prior err (%.3f,%.3f,%.2f) pts %zu: %s cand %zu seeds %zu sol %zu\n",
      tp.kind.c_str(), id.c_str(), tp.pose.x, tp.pose.y, tp.pose.yaw / kDeg, ea, ec, ey / kDeg, used.size(),
      res.acquire.c_str(), res.candidates, res.seeds, res.solutions);
    auto show = [&](const char * tag, const MatchResult & r) {
        double al, ac, dy, sa, sc, sy;
        errors(r.pose, tp.pose, al, ac, dy);
        sigmas3(r.cov, tp.pose.yaw, sa, sc, sy);
        std::printf("  %-6s err (%.3f,%.3f,%.2f) sig (%.3f,%.3f,%.2f) frac %.3f rms %.4f rounds %d %s %s\n", tag, al,
          ac, dy / kDeg, sa, sc, sy / kDeg, r.points ? double(r.inliers) / r.points : 0.0, r.rms_m, r.rounds,
          r.valid ? "valid" : "INVALID", r.reason.c_str());
      };
    for (const auto & r : refined) {
      show("seed", r);
    }
    show("result", res.fit);
    MatchParams rp = mp;
    rp.max_correction_m = 1.0;
    rp.max_correction_yaw_rad = 1.0;
    show("truth", match_to_map_from(used, c.map, tp.pose, prior, rp));
    rp.max_rounds = 30;
    show("truth30", match_to_map_from(used, c.map, tp.pose, prior, rp));
    return 0;
  }
  return 1;
}
// --- one search at a given true pose (a frame from a simulator run) -------------

// at <dir> x y yaw_deg prior_along prior_across prior_yaw_deg sig_along sig_across sig_yaw_deg views [k v]:
// views with independent noise at the true pose, the prior offset from it (rover frame), the search with
// those sigmas; per view the result's error and sigma along / across / yaw.
int run_at(const Course & c, const Pose2 & truth, double pa, double pc, double py, const Uncertainty & unc, int views,
  const AcquireParams & ap)
{
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  const MatchParams mp;
  const Pose2 prior = offset(truth, pa, pc, py);
  std::printf("at (%.3f, %.3f, %.2f deg), prior offset (%.3f, %.3f, %.2f deg), sigmas (%.3f, %.4f, %.3f deg), %d views\n",
    truth.x, truth.y, truth.yaw / kDeg, pa, pc, py / kDeg, unc.along, unc.across, unc.yaw / kDeg, views);
  int wrong = 0, none = 0;
  for (int v = 0; v < views; ++v) {
    std::mt19937 rng(seed_of("at", 5000 + static_cast<uint32_t>(v)));
    const auto pts = vm.view(truth, rng, lane_synth::NoiseModel{});
    const auto used = not_occluded(pts, c, prior, 0.198, 0.018);
    const LocateResult res = locate(used, c.map, c.field, prior, unc, mp, ap);
    if (!res.fit.valid) {
      ++none;
      std::printf("  view %2d: %s %s, no fit: %s\n", v, res.acquisition ? "acq" : "trk", res.acquire.c_str(),
        res.fit.reason.c_str());
      continue;
    }
    double al, ac, dy, sa, sc, sy;
    errors(res.fit.pose, truth, al, ac, dy);
    sigmas3(res.fit.cov, truth.yaw, sa, sc, sy);
    const bool bad = std::abs(al) > 3.0 * sa || std::abs(ac) > 3.0 * sc;
    wrong += bad ? 1 : 0;
    std::printf("  view %2d: %s %s cand %zu sol %zu best %.2f second %.2f pts %zu: err (%.3f, %.4f, %.2f) sig (%.3f, "
      "%.4f, %.2f)%s\n", v, res.acquisition ? "acq" : "trk", res.acquire.c_str(), res.candidates, res.solutions,
      res.best_fraction, res.second_fraction, used.size(), al, ac, dy / kDeg, sa, sc, sy / kDeg,
      bad ? "  BEYOND 3 SIGMA" : "");
  }
  std::printf("views %d: no fit %d, beyond 3 sigma %d\n", views, none, wrong);
  return 0;
}

// --- where the along information of a view comes from -------------------------

int run_diag(const Course & c, const std::string & place, int views, double prior_along, const AcquireParams & ap)
{
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  const MatchParams mp;
  const Pose2 truth = c.places.at(place);
  const Pose2 prior = offset(truth, prior_along, 0.0, 0.0);
  const double ch = std::cos(truth.yaw), sh = std::sin(truth.yaw);
  std::printf("diag at %s (%.2f, %.2f, %.0f deg), %d views, prior %.3f m along\n", place.c_str(), truth.x, truth.y,
    truth.yaw / kDeg, views, prior_along);
  struct SegInfo {double info_off = 0, info_ok = 0; int n_off = 0, n_ok = 0;};
  std::map<int, SegInfo> seg;
  double total_off = 0, total_ok = 0;
  int n_off_views = 0, n_ok_views = 0;
  std::vector<double> prof_t;
  for (int k = -10; k <= 25; ++k) {
    prof_t.push_back(0.01 * k);
  }
  std::vector<double> prof_off(prof_t.size(), 0.0), prof_ok(prof_t.size(), 0.0);
  for (int v = 0; v < views; ++v) {
    std::mt19937 rng(seed_of(place, 1000 + static_cast<uint32_t>(v)));
    const auto pts = vm.view(truth, rng, lane_synth::NoiseModel{});
    const auto used = not_occluded(pts, c, prior, 0.198, 0.018);
    const LocateResult res = locate(used, c.map, c.field, prior, Uncertainty{}, mp, ap);
    const MatchResult & r = res.fit;
    double al, ac, dy, sa, sc, sy;
    errors(r.pose, truth, al, ac, dy);
    sigmas3(r.cov, truth.yaw, sa, sc, sy);
    const MatchResult raw = match_to_map(used, c.map, prior, mp);
    double ral, rac, rdy, rsa, rsc, rsy;
    errors(raw.pose, truth, ral, rac, rdy);
    sigmas3(raw.cov, truth.yaw, rsa, rsc, rsy);
    const bool off = std::abs(al) > 0.08;
    std::printf("  view %2d: %s err along %.3f across %.4f yaw %.2f | sigma along %.3f (fit alone %.3f, widened %d, "
      "profile var %.5f lambda %.6f steps %d) pts %zu\n", v, r.valid ? "valid" : "INVALID", al, ac, dy / kDeg, sa, rsa,
      res.profile_widened ? 1 : 0, res.profile_var, res.profile_lambda, res.profile_steps, used.size());
    (off ? n_off_views : n_ok_views)++;
    // along information per matched map segment at the fit
    const double c0 = std::cos(r.pose.yaw), s0 = std::sin(r.pose.yaw);
    const double var0 = mp.sigma_floor_m * mp.sigma_floor_m;
    for (const auto & q : used) {
      const double px = r.pose.x + c0 * q.x - s0 * q.y, py = r.pose.y + s0 * q.x + c0 * q.y;
      double d;
      const int j = c.map.nearest(px, py, q.paint, mp.gate_m, &d);
      if (j < 0) {
        continue;
      }
      const Segment & g = c.map.segments()[static_cast<std::size_t>(j)];
      const double L = std::hypot(g.bx - g.ax, g.by - g.ay);
      const double nx = -(g.by - g.ay) / L, ny = (g.bx - g.ax) / L;
      const double res_m = nx * (px - g.ax) + ny * (py - g.ay);
      const double nbx = c0 * nx + s0 * ny, nby = -s0 * nx + c0 * ny;
      const double var = var0 + nbx * nbx * q.cxx + 2 * nbx * nby * q.cxy + nby * nby * q.cyy;
      const double e = res_m / std::sqrt(var);
      const double w = std::abs(e) <= mp.huber_k ? 1.0 : mp.huber_k / std::abs(e);
      const double n_along = nx * ch + ny * sh;
      const double info = w * n_along * n_along / var;
      SegInfo & si = seg[j];
      if (off) {
        si.info_off += info;
        si.n_off++;
        total_off += info;
      } else {
        si.info_ok += info;
        si.n_ok++;
        total_ok += info;
      }
    }
    // robust cost along the heading from the truth (x2 Huber, gate cap)
    for (std::size_t i = 0; i < prof_t.size(); ++i) {
      // the robust cost of lane_acquire at a fixed pose (Huber x2, gate cap)
      const Pose2 qp = offset(truth, prof_t[i], 0.0, 0.0);
      const double cq = std::cos(qp.yaw), sq = std::sin(qp.yaw);
      double cost = 0.0;
      for (const auto & q : used) {
        const double px = qp.x + cq * q.x - sq * q.y, py = qp.y + sq * q.x + cq * q.y;
        double d;
        const int j = c.map.nearest(px, py, q.paint, mp.gate_m, &d);
        double nx = 1.0, ny = 0.0, rr = mp.gate_m;
        if (j >= 0) {
          const Segment & g = c.map.segments()[static_cast<std::size_t>(j)];
          const double L = std::hypot(g.bx - g.ax, g.by - g.ay);
          nx = -(g.by - g.ay) / L;
          ny = (g.bx - g.ax) / L;
          rr = std::min(mp.gate_m, std::abs(nx * (px - g.ax) + ny * (py - g.ay)));
        }
        const double nbx = cq * nx + sq * ny, nby = -sq * nx + cq * ny;
        const double var = var0 + nbx * nbx * q.cxx + 2 * nbx * nby * q.cxy + nby * nby * q.cyy;
        const double e = rr / std::sqrt(var), k = mp.huber_k;
        cost += e <= k ? e * e : 2 * k * e - k * k;
      }
      (off ? prof_off : prof_ok)[i] += cost;
    }
  }
  std::printf("views off (> 8 cm along): %d, ok: %d\n", n_off_views, n_ok_views);
  std::vector<std::pair<double, int>> order;
  for (const auto & [j, si] : seg) {
    order.push_back({-(si.info_off / std::max(1, n_off_views) + si.info_ok / std::max(1, n_ok_views)), j});
  }
  std::sort(order.begin(), order.end());
  std::printf("segment (x1,y1)-(x2,y2) paint | share of along information in off views (points per view) | in ok views\n");
  for (std::size_t k = 0; k < order.size() && k < 12; ++k) {
    const int j = order[k].second;
    const SegInfo & si = seg[j];
    const Segment & g = c.map.segments()[static_cast<std::size_t>(j)];
    std::printf("  #%d (%.2f,%.2f)-(%.2f,%.2f) %s | %.2f (%.1f) | %.2f (%.1f)\n", j, g.ax, g.ay, g.bx, g.by,
      paint_name(g.paint), total_off > 0 ? si.info_off / total_off : 0.0,
      static_cast<double>(si.n_off) / std::max(1, n_off_views), total_ok > 0 ? si.info_ok / total_ok : 0.0,
      static_cast<double>(si.n_ok) / std::max(1, n_ok_views));
  }
  std::printf("cost along the heading from the truth (matcher chi2 + cap for unmatched), mean per view: t m | off | ok\n");
  for (std::size_t i = 0; i < prof_t.size(); ++i) {
    std::printf("  %+.2f | %.1f | %.1f\n", prof_t[i], prof_off[i] / std::max(1, n_off_views),
      prof_ok[i] / std::max(1, n_ok_views));
  }
  return 0;
}

// --- real frames: the lane node's frame dump replayed (bench) -------------------
//
// A recording <rec> (study_real_prep.py from a simulator session with
// --lane-frame-dump and the step-3 frame recorder): frames.txt (the dump:
// every frame's points with paint, covariance and occlusion flag, the prior
// and uncertainty the node had, its result), odom.txt (TF odom -> base_link,
// "t x y yaw"), truth.txt (Gazebo, course frame), states.txt (logged position
// changes "t name"), meta.txt ("t_prior T").

struct RealFrame
{
  long id{0};
  double stamp{0.0}, now{0.0};
  Pose2 prior;
  Uncertainty u;
  double u_age{-1.0};
  bool valid{false}, acq{false};
  std::string acquire;
  Pose2 pose;
  std::array<double, 9> cov{};
  std::size_t matched{0}, inliers{0};
  double rms{0.0}, ms{0.0};
  std::vector<FloorPoint> pts;
  std::vector<uint8_t> occ;
};

struct Timed
{
  double t;
  Pose2 p;
};

struct Recording
{
  std::vector<RealFrame> frames;
  std::vector<Timed> odom, truth;
  std::vector<std::pair<double, std::string>> states;
  double t_prior{NAN};
};

std::vector<Timed> read_timed(const std::string & path)
{
  std::vector<Timed> v;
  std::ifstream f(path);
  Timed s{};
  while (f >> s.t >> s.p.x >> s.p.y >> s.p.yaw) {
    if (v.empty() || s.t > v.back().t) {
      v.push_back(s);
    }
  }
  return v;
}

Recording load_recording(const std::string & rd)
{
  Recording r;
  std::ifstream f(rd + "/frames.txt");
  std::string line;
  bool have = false;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream is(line);
    std::string tag;
    is >> tag;
    if (tag == "F") {
      RealFrame fr;
      int uk = 0, v = 0, a = 0;
      std::size_t n = 0;
      is >> fr.id >> fr.stamp >> fr.now >> fr.prior.x >> fr.prior.y >> fr.prior.yaw >> uk >> fr.u.along >>
        fr.u.across >> fr.u.yaw >> fr.u_age >> n >> v >> a >> fr.acquire >> fr.pose.x >> fr.pose.y >> fr.pose.yaw;
      for (auto & c : fr.cov) {
        is >> c;
      }
      is >> fr.matched >> fr.inliers >> fr.rms >> fr.ms;
      fr.u.known = uk != 0;
      fr.valid = v != 0;
      fr.acq = a != 0;
      fr.pts.reserve(n);
      r.frames.push_back(std::move(fr));
      have = true;
    } else if (tag == "p" && have) {
      FloorPoint q;
      unsigned paint = 0, pixels = 0, occ = 0;
      is >> q.x >> q.y >> paint >> pixels >> q.cxx >> q.cxy >> q.cyy >> occ;
      q.paint = static_cast<uint8_t>(paint);
      q.pixels = static_cast<uint16_t>(pixels);
      r.frames.back().pts.push_back(q);
      r.frames.back().occ.push_back(static_cast<uint8_t>(occ));
    }
  }
  r.odom = read_timed(rd + "/odom.txt");
  r.truth = read_timed(rd + "/truth.txt");
  std::ifstream g(rd + "/states.txt");
  double t;
  std::string name;
  while (g >> t >> name) {
    r.states.emplace_back(t, name);
  }
  std::ifstream m(rd + "/meta.txt");
  std::string key;
  while (m >> key >> t) {
    if (key == "t_prior") {
      r.t_prior = t;
    }
  }
  std::printf("recording %s: %zu frames (%.1f .. %.1f s), odometry %zu, truth %zu, logged states %zu\n", rd.c_str(),
    r.frames.size(), r.frames.empty() ? NAN : r.frames.front().stamp, r.frames.empty() ? NAN : r.frames.back().stamp,
    r.odom.size(), r.truth.size(), r.states.size());
  return r;
}

// Pose at t: linear between samples; latest: the newest sample at or before t.
bool at_time(const std::vector<Timed> & v, double t, Pose2 & out, bool latest = false)
{
  if (v.empty() || t < v.front().t) {
    return false;
  }
  auto it = std::upper_bound(v.begin(), v.end(), t, [](double a, const Timed & b) {return a < b.t;});
  if (it == v.end()) {
    out = v.back().p;
    return t - v.back().t < 0.5;
  }
  const Timed & b = *it;
  const Timed & a = *(it - 1);
  if (latest) {
    out = a.p;
    return true;
  }
  const double f = (t - a.t) / std::max(1e-9, b.t - a.t);
  out = Pose2{a.p.x + f * (b.p.x - a.p.x), a.p.y + f * (b.p.y - a.p.y),
    a.p.yaw + f * std::remainder(b.p.yaw - a.p.yaw, 2 * M_PI)};
  return true;
}

// The matcher's robust cost at a fixed pose (as lane_acquire.cpp's): Huber
// rho of the point-to-line residual over its sigma, capped at the gate; a
// point without a line within the gate costs the cap.
double cost_at(const std::vector<FloorPoint> & points, const LineMap & map, const Pose2 & p, const MatchParams & P,
  std::size_t * unmatched = nullptr)
{
  const double s0 = P.sigma_floor_m * P.sigma_floor_m, k = P.huber_k;
  auto rho2 = [k](double e) {e = std::abs(e); return e <= k ? e * e : 2.0 * k * e - k * k;};
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  double cost = 0.0;
  std::size_t um = 0;
  for (const auto & q : points) {
    const double px = p.x + c * q.x - s * q.y, py = p.y + s * q.x + c * q.y;
    double d;
    const int j = map.nearest(px, py, q.paint, P.gate_m, &d);
    double nx = 1.0, ny = 0.0, r = P.gate_m;
    if (j >= 0) {
      const Segment & sg = map.segments()[static_cast<std::size_t>(j)];
      const double L = std::hypot(sg.bx - sg.ax, sg.by - sg.ay);
      nx = -(sg.by - sg.ay) / L;
      ny = (sg.bx - sg.ax) / L;
      r = std::min(P.gate_m, std::abs(nx * (px - sg.ax) + ny * (py - sg.ay)));
    } else {
      ++um;
    }
    const double nbx = c * nx + s * ny, nby = -s * nx + c * ny;
    const double var = s0 + nbx * nbx * q.cxx + 2.0 * nbx * nby * q.cxy + nby * nby * q.cyy;
    cost += rho2(r / std::sqrt(var));
  }
  if (unmatched != nullptr) {
    *unmatched = um;
  }
  return cost;
}

struct RealConfig
{
  Pose2 start;                 // the place (truth of the session's start)
  double err_along{0.0}, err_across{0.0}, err_yaw{0.0};   // start error (rover frame)
  double sigma_xy{0.10}, sigma_yaw{10.0 * kDeg};
  AcquireParams ap;
  MatchParams mp;
  TrackerOptions to;
  long stop_after_frame{-1};   // analyse: stop before this frame
  // F11 bench: at the first motion (truth 2 cm from where it was at the first frame) one lane pose this far
  // along from the truth (NAN = off) with this sigma along (across 2 mm, yaw 0.1 deg) instead of the search.
  double inject_along{NAN}, inject_sigma{0.043};
  double inject_t{NAN};        // instead: at the first frame at or after this time (s after the first frame)
};

struct RealOut
{
  bool confirmed_ever{false};
  double t_confirm{NAN}, d_confirm{NAN};
  int fallbacks{0};
  bool unknown_ever{false};
  double t_unknown{NAN};
  // jump: an accepted lane pose after which the estimate is more than 0.15 m from the truth and that
  // moved it more than 0.05 m further away
  int jumps{0};
  double worst_jump{0.0};       // the largest increase of the error by one update (m)
  std::string jump_list;
  std::vector<double> e_along, e_across, e_yaw;   // after the first confirmation, 10 Hz, abs
  int samples{0}, beyond3{0};   // 10 Hz samples while known; any axis |error| / sigma > 3
  int beyond3_axis[3]{0, 0, 0};  // along, across, yaw
  std::vector<double> m_along;  // after the first confirmation, moving (>= 0.05 m/s), abs
  int frames{0}, acq{0}, poses{0}, accepted{0};
  int fit_b3_along{0};          // valid fits with |along error| / reported sigma > 3
  double fit_worst_along{0.0};  // the largest such ratio
  std::vector<double> ms;
  std::vector<std::pair<double, std::string>> states;
  // check against the session: estimate error (replay - logged) at each frame's stamp
  std::vector<double> d_along, d_across, d_yaw;
  // F11 bench: the injection
  bool injected{false}, inject_accepted{false};
  double t_inject{NAN}, inject_err{NAN};      // time (after the first frame), error right after it
  double t_back{NAN};                         // first tick after it with the position error < 5 cm (s after it)
  double max_after_back{0.0};                 // the largest position error after that
  double max_after_inject{0.0};
  bool unknown_after_inject{false}, confirmed_after_inject{false};
  std::string states_after_inject;
  // the last 10 Hz sample: estimate error (along, across m; yaw rad) and the state
  double end_along{NAN}, end_across{NAN}, end_yaw{NAN};
  // analyse: the state at the stop frame
  Pose2 stop_prior;
  Uncertainty stop_u;
  bool stopped{false};
};

Transform2 tf2(const Pose2 & p) {return Transform2{p.x, p.y, p.yaw};}

RealOut real_replay(const Course & c, const Recording & rec, const RealConfig & cfg, bool log)
{
  RealOut out;
  const bool trace = log && std::getenv("REAL_TRACE") != nullptr;
  CoursePositionTracker tr(cfg.to);
  if (rec.frames.empty() || rec.odom.empty()) {
    return out;
  }
  double t0 = std::isfinite(rec.t_prior) ? rec.t_prior : rec.frames.front().stamp - 0.2;
  Pose2 q0;
  if (!at_time(rec.odom, t0, q0, true)) {
    t0 = rec.odom.front().t;
    q0 = rec.odom.front().p;
  }
  const Pose2 prior0 = offset(cfg.start, cfg.err_along, cfg.err_across, cfg.err_yaw);
  tr.set_prior(tf2(prior0), cov_from_rover_sigmas(cfg.sigma_xy, cfg.sigma_xy, cfg.sigma_yaw, prior0.yaw), tf2(q0), t0,
    Source::kPlace);
  Position last = tr.position();
  out.states.emplace_back(t0, position_name(last));
  bool have_u = false;
  double u_t = 0.0;
  RoverSigmas u_sig;
  double path = 0.0;
  Pose2 last_truth;
  bool have_truth = false;
  auto note_state = [&](double t) {
      if (tr.position() != last) {
        if (last == Position::kConfirmed) {
          ++out.fallbacks;
        }
        if (tr.position() == Position::kConfirmed && !out.confirmed_ever) {
          out.confirmed_ever = true;
          out.t_confirm = t - rec.frames.front().stamp;
          out.d_confirm = path;
        }
        if (tr.position() == Position::kUnknown && !out.unknown_ever) {
          out.unknown_ever = true;
          out.t_unknown = t - rec.frames.front().stamp;
        }
        if (out.injected) {
          out.unknown_after_inject = out.unknown_after_inject || tr.position() == Position::kUnknown;
          out.confirmed_after_inject = tr.position() == Position::kConfirmed;
          char b[64];
          std::snprintf(b, sizeof(b), " %.2f %s;", t - rec.frames.front().stamp, position_name(tr.position()));
          out.states_after_inject += b;
        }
        last = tr.position();
        out.states.emplace_back(t, position_name(last));
        if (log) {
          std::printf("  t %.2f: %s (%s)\n", t, position_name(last), tr.detail().c_str());
        }
      }
    };
  auto tick = [&](double t) {
      Pose2 q, truth;
      if (!at_time(rec.odom, t, q, true)) {
        return;
      }
      tr.odometry(tf2(q), t);
      note_state(t);
      if (tr.known()) {
        have_u = true;
        u_t = t;
        u_sig = tr.sigmas();
      } else {
        have_u = false;
      }
      if (at_time(rec.truth, t, truth)) {
        double step = 0.0;
        if (have_truth) {
          step = std::hypot(truth.x - last_truth.x, truth.y - last_truth.y);
          path += step;
        }
        last_truth = truth;
        have_truth = true;
        Pose2 qi;
        if (tr.known() && at_time(rec.odom, t, qi)) {
          // the estimate at t (odometry interpolated to t, not the newest sample the tracker got)
          const Transform2 b = compose(tr.filter().state(), tf2(qi));
          double al, ac, dy;
          errors(Pose2{b.x, b.y, b.yaw}, truth, al, ac, dy);
          if (out.injected && t >= out.t_inject + rec.frames.front().stamp) {
            const double e = std::hypot(al, ac);
            out.max_after_inject = std::max(out.max_after_inject, e);
            if (std::isfinite(out.t_back)) {
              out.max_after_back = std::max(out.max_after_back, e);
            } else if (e < 0.05 && out.inject_accepted) {
              out.t_back = t - rec.frames.front().stamp - out.t_inject;
            }
          }
          const RoverSigmas sg = tr.sigmas();
          out.end_along = al;
          out.end_across = ac;
          out.end_yaw = dy;
          ++out.samples;
          const bool b3[3] = {std::abs(al) > 3.0 * sg.along, std::abs(ac) > 3.0 * sg.across,
            std::abs(dy) > 3.0 * sg.yaw};
          if (b3[0] || b3[1] || b3[2]) {
            ++out.beyond3;
            if (std::getenv("REAL_B3") != nullptr) {   // each such sample (diagnosis)
              std::printf("    b3 t %.1f along %+.4f (sigma %.4f) across %+.4f (%.4f) yaw %+.3f (%.3f) deg, %s, "
                "step %.4f m\n", t - rec.frames.front().stamp, al, sg.along, ac, sg.across, dy / kDeg, sg.yaw / kDeg,
                position_name(tr.position()), step);
            }
          }
          for (int k = 0; k < 3; ++k) {
            out.beyond3_axis[k] += b3[k] ? 1 : 0;
          }
          if (out.confirmed_ever) {
            if (step >= 0.005) {
              out.m_along.push_back(std::abs(al));
            }
            out.e_along.push_back(std::abs(al));
            out.e_across.push_back(std::abs(ac));
            out.e_yaw.push_back(std::abs(dy) / kDeg);
          }
        }
      }
    };
  tr.odometry(tf2(q0), t0);
  double next_tick = t0 + 0.1;
  for (const RealFrame & fr : rec.frames) {
    if (fr.now < t0) {
      continue;
    }
    while (next_tick <= fr.now) {
      tick(next_tick);
      next_tick += 0.1;
    }
    if (!tr.known()) {
      continue;   // the lane node has no course -> base: the frame is not processed
    }
    Pose2 qs, truth;
    if (!at_time(rec.odom, fr.stamp, qs) || !at_time(rec.truth, fr.stamp, truth)) {
      continue;
    }
    const Transform2 pb = compose(tr.filter().state(), tf2(qs));
    const Pose2 prior{pb.x, pb.y, pb.yaw};
    Uncertainty unc;
    if (have_u && fr.now - u_t <= 1.0) {
      unc = Uncertainty{true, u_sig.along, u_sig.across, u_sig.yaw};
    }
    if (cfg.stop_after_frame >= 0 && fr.id >= cfg.stop_after_frame) {
      out.stop_prior = prior;
      out.stop_u = unc;
      out.stopped = true;
      return out;
    }
    // check: this replay's estimate error against the logged one at the stamp
    {
      double al, ac, dy, la, lc, ly;
      errors(prior, truth, al, ac, dy);
      errors(fr.prior, truth, la, lc, ly);
      out.d_along.push_back(std::abs(al - la));
      out.d_across.push_back(std::abs(ac - lc));
      out.d_yaw.push_back(std::abs(std::remainder(dy - ly, 2 * M_PI)) / kDeg);
    }
    const auto occ = occluded_points(fr.pts, c.occluders, prior, 0.198, 0.018, 0.05);
    std::vector<FloorPoint> used;
    for (std::size_t i = 0; i < fr.pts.size(); ++i) {
      if (!occ[i]) {
        used.push_back(fr.pts[i]);
      }
    }
    if (std::isfinite(cfg.inject_along) && !out.injected) {
      Pose2 t0p;
      const bool due = std::isfinite(cfg.inject_t) ? fr.stamp - rec.frames.front().stamp >= cfg.inject_t :
        (at_time(rec.truth, rec.frames.front().stamp, t0p) && std::hypot(truth.x - t0p.x, truth.y - t0p.y) >= 0.02);
      if (due) {
        // F11 bench: one wrong lane pose instead of this frame's search
        const Pose2 z = offset(truth, cfg.inject_along, 0.0, 0.0);
        const Mat3 R = cov_from_rover_sigmas(cfg.inject_sigma, 0.002, 0.1 * kDeg, truth.yaw);
        const auto up = tr.lane_pose(tf2(z), R, tf2(qs), fr.stamp);
        out.injected = true;
        out.inject_accepted = up.accepted;
        out.t_inject = fr.stamp - rec.frames.front().stamp;
        out.confirmed_after_inject = tr.confirmed();
        const Transform2 after = compose(tr.filter().state(), tf2(qs));
        out.inject_err = std::hypot(after.x - truth.x, after.y - truth.y);
        if (log) {
          std::printf("  t %.2f frame %ld: injected lane pose %+.3f m along (sigma %.3f): %s, error after %.3f m\n",
            out.t_inject, fr.id, cfg.inject_along, cfg.inject_sigma, up.accepted ? "accepted" : "refused",
            out.inject_err);
        }
        tr.lane_frame(true, false, fr.now, used.size() >= 40);   // the injected pose counted itself
        note_state(fr.now);
        ++out.frames;
        continue;
      }
    }
    const auto t_a = std::chrono::steady_clock::now();
    const LocateResult res = locate(used, c.map, c.field, prior, unc, cfg.mp, cfg.ap);
    out.ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_a).count());
    ++out.frames;
    out.acq += res.acquisition ? 1 : 0;
    bool accepted = false;
    if (res.fit.valid) {
      ++out.poses;
      {
        double fal, fac, fdy, sa, sc, sy;
        errors(res.fit.pose, truth, fal, fac, fdy);
        sigmas3(res.fit.cov, truth.yaw, sa, sc, sy);
        const double r = std::abs(fal) / std::max(1e-12, sa);
        out.fit_b3_along += r > 3.0 ? 1 : 0;
        out.fit_worst_along = std::max(out.fit_worst_along, r);
      }
      const auto & P = res.fit.cov;
      const Mat3 R{P[0], P[1], P[2], P[3], P[4], P[5], P[6], P[7], P[8]};
      const Transform2 before = compose(tr.filter().state(), tf2(qs));
      const auto up = tr.lane_pose(tf2(res.fit.pose), R, tf2(qs), fr.stamp);
      accepted = up.accepted;
      if (accepted) {
        ++out.accepted;
        const Transform2 after = compose(tr.filter().state(), tf2(qs));
        const double eb = std::hypot(before.x - truth.x, before.y - truth.y);
        const double ea = std::hypot(after.x - truth.x, after.y - truth.y);
        out.worst_jump = std::max(out.worst_jump, ea - eb);
        if (ea > 0.15 && ea - eb > 0.05) {
          ++out.jumps;
          char buf[160];
          std::snprintf(buf, sizeof(buf), " [frame %ld t %.2f: %.3f -> %.3f m]", fr.id, fr.stamp - rec.frames.front().stamp,
            eb, ea);
          out.jump_list += buf;
        }
      }
    }
    if (trace) {
      double pal, pac, pdy, fal = NAN, fac = NAN, fdy = NAN, sa = NAN, sc = NAN, sy = NAN;
      errors(prior, truth, pal, pac, pdy);
      if (res.fit.valid || res.acquire == "ambiguous") {
        errors(res.fit.pose, truth, fal, fac, fdy);
        sigmas3(res.fit.cov, truth.yaw, sa, sc, sy);
      }
      std::printf("    frame %ld t %.2f %s %s prior err (%.3f,%.3f,%.2f) u (%.3f,%.3f,%.2f) -> %s fit err (%.3f,%.3f,%.2f) "
        "sig (%.3f,%.3f,%.2f) n %zu %s\n", fr.id, fr.stamp - rec.frames.front().stamp, res.acquisition ? "acq" : "trk",
        res.acquire.c_str(), pal, pac, pdy / kDeg, unc.along, unc.across, unc.yaw / kDeg,
        res.fit.valid ? (accepted ? "ACC" : "rej") : "none", fal, fac, fdy / kDeg, sa, sc, sy / kDeg, used.size(),
        position_name(tr.position()));
    }
    tr.lane_frame(res.fit.valid, res.ambiguous, fr.now, used.size() >= 40);
    note_state(fr.now);
  }
  const double t_end = std::min(rec.odom.back().t, rec.truth.empty() ? rec.odom.back().t : rec.truth.back().t);
  while (next_tick <= t_end) {
    tick(next_tick);
    next_tick += 0.1;
  }
  return out;
}

void print_real(const std::string & title, const RealOut & o)
{
  std::printf("%s: confirmed %s", title.c_str(), o.confirmed_ever ? "" : "never");
  if (o.confirmed_ever) {
    std::printf("after %.1f s / %.2f m", o.t_confirm, o.d_confirm);
  }
  std::printf("; jumps %d%s; fell back %d; unknown %s", o.jumps, o.jump_list.c_str(), o.fallbacks,
    o.unknown_ever ? "yes" : "no");
  if (!o.e_along.empty()) {
    std::printf("; after confirmation (n %zu) across %.1f / %.1f mm, along %.1f / %.1f cm, yaw %.2f / %.2f deg",
      o.e_across.size(), 1000 * pct(o.e_across, 0.95), 1000 * pct(o.e_across, 1.0), 100 * pct(o.e_along, 0.95),
      100 * pct(o.e_along, 1.0), pct(o.e_yaw, 0.95), pct(o.e_yaw, 1.0));
  }
  if (!o.m_along.empty()) {
    std::printf(", moving along %.1f / %.1f cm", 100 * pct(o.m_along, 0.95), 100 * pct(o.m_along, 1.0));
  }
  std::printf("; |err|/sigma > 3: %d of %d (along %d, across %d, yaw %d); largest increase by one update %.3f m; frames "
    "%d (search %d), poses %d, accepted %d; fits above 3 sigma along %d (largest %.2f); ms median %.2f max %.2f\n",
    o.beyond3, o.samples, o.beyond3_axis[0], o.beyond3_axis[1], o.beyond3_axis[2], o.worst_jump, o.frames, o.acq,
    o.poses, o.accepted, o.fit_b3_along, o.fit_worst_along, pct(o.ms, 0.5), pct(o.ms, 1.0));
  std::printf("    end: %s, last error along %+.4f across %+.4f m yaw %+.3f deg\n",
    o.states.empty() ? "-" : o.states.back().second.c_str(), o.end_along, o.end_across, o.end_yaw / kDeg);
}

RealConfig real_config(const Course & c, int argc, char ** argv, int first, const AcquireParams & ap)
{
  RealConfig cfg;
  cfg.start = c.places.at("start");
  cfg.ap = ap;
  auto & to = cfg.to;
  to.filter.q_xy = 0.003 * 0.003;
  to.filter.q_yaw = std::pow(0.05 * kDeg, 2);
  to.filter.q_along_per_m = 0.02 * 0.02;
  to.filter.q_across_per_m = 0.01 * 0.01;
  to.filter.q_yaw_per_m = std::pow(0.3 * kDeg, 2);
  to.same_view_xy_m = g_same_view_xy_m;
  to.same_view_yaw_rad = g_same_view_yaw_rad;
  to.support_streak = g_support_streak;
  if (!g_widen) {   // else the node's: its start sigmas (0.10 m, 10 deg), whatever the prior's
    to.widen_sigma_xy_m = 0.0;
    to.widen_sigma_yaw_rad = 0.0;
  }
  for (int i = first; i + 1 < argc; i += 2) {
    const std::string k = argv[i];
    const double v = std::atof(argv[i + 1]);
    if (k == "err_along") {cfg.err_along = v;}
    if (k == "err_across") {cfg.err_across = v;}
    if (k == "err_yaw") {cfg.err_yaw = v * kDeg;}
    if (k == "start_x") {cfg.start.x = v;}
    if (k == "start_y") {cfg.start.y = v;}
    if (k == "start_yaw") {cfg.start.yaw = v * kDeg;}
    if (k == "inject_along") {cfg.inject_along = v;}
    if (k == "inject_sigma") {cfg.inject_sigma = v;}
    if (k == "inject_t") {cfg.inject_t = v;}
  }
  return cfg;
}

// real <dir> <rec> [k v]: one replay of the recording (err_along / err_across / err_yaw: start error;
// REAL_TRACE=1 every frame), with the check against the session.
int run_real(const Course & c, const Recording & rec, const RealConfig & cfg)
{
  std::printf("start error (%.3f, %.3f, %.2f deg)\n", cfg.err_along, cfg.err_across, cfg.err_yaw / kDeg);
  const RealOut o = real_replay(c, rec, cfg, true);
  print_real("replay", o);
  if (o.injected) {
    std::printf("INJECT at %.2f s: %s, error right after %.3f m, largest after %.3f m; back within 5 cm after %.2f s "
      "(largest error after that %.3f m); confirmed at the end %d; unknown after it %d; states after:%s\n",
      o.t_inject, o.inject_accepted ? "accepted" : "refused", o.inject_err, o.max_after_inject, o.t_back,
      o.max_after_back, o.confirmed_after_inject ? 1 : 0, o.unknown_after_inject ? 1 : 0,
      o.states_after_inject.c_str());
  }
  std::printf("check against the session (estimate error at each frame's stamp, replay - logged, n %zu): along "
    "p95 %.1f max %.1f mm, across p95 %.2f max %.2f mm, yaw p95 %.3f max %.3f deg\n", o.d_along.size(),
    1000 * pct(o.d_along, 0.95), 1000 * pct(o.d_along, 1.0), 1000 * pct(o.d_across, 0.95),
    1000 * pct(o.d_across, 1.0), pct(o.d_yaw, 0.95), pct(o.d_yaw, 1.0));
  std::printf("states replay:");
  for (const auto & s : o.states) {
    std::printf(" %.2f %s;", s.first, s.second.c_str());
  }
  std::printf("\nstates logged:");
  for (const auto & s : rec.states) {
    std::printf(" %.2f %s;", s.first, s.second.c_str());
  }
  std::printf("\n");
  return 0;
}

// realgrid <dir> <rec> [k v]: the bench, 45 start errors.
int run_real_grid(const Course & c, const Recording & rec, RealConfig cfg)
{
  const double al[5] = {-0.2, -0.1, 0.0, 0.1, 0.2}, ac[3] = {-0.08, 0.0, 0.08}, yw[3] = {-8, 0, 8};
  int n = 0, confirmed = 0, jumps = 0, jump_runs = 0, fell = 0, unknown = 0, b3_runs = 0;
  long b3 = 0, samples = 0, b3a[3] = {0, 0, 0}, fb3 = 0, fits = 0, frames = 0, acqf = 0;
  int fb3_runs = 0;
  double fworst = 0.0;
  std::vector<double> tc, pa, ma, pc, mc, py, my, mpa, mma, wj, msall;
  for (double a : al) {
    for (double x : ac) {
      for (double y : yw) {
        cfg.err_along = a;
        cfg.err_across = x;
        cfg.err_yaw = y * kDeg;
        const RealOut o = real_replay(c, rec, cfg, std::getenv("REAL_TRACE") != nullptr);
        char title[96];
        std::snprintf(title, sizeof(title), "  err (%+.2f, %+.2f, %+2.0f)", a, x, y);
        print_real(title, o);
        ++n;
        confirmed += o.confirmed_ever ? 1 : 0;
        jumps += o.jumps;
        jump_runs += o.jumps > 0 ? 1 : 0;
        fell += o.fallbacks > 0 ? 1 : 0;
        unknown += o.unknown_ever ? 1 : 0;
        b3_runs += o.beyond3 > 0 ? 1 : 0;
        b3 += o.beyond3;
        samples += o.samples;
        for (int k = 0; k < 3; ++k) {
          b3a[k] += o.beyond3_axis[k];
        }
        wj.push_back(o.worst_jump);
        fb3 += o.fit_b3_along;
        fb3_runs += o.fit_b3_along > 0 ? 1 : 0;
        fits += o.poses;
        frames += o.frames;
        acqf += o.acq;
        fworst = std::max(fworst, o.fit_worst_along);
        msall.insert(msall.end(), o.ms.begin(), o.ms.end());
        if (!o.m_along.empty()) {
          mpa.push_back(pct(o.m_along, 0.95));
          mma.push_back(pct(o.m_along, 1.0));
        }
        if (o.confirmed_ever) {
          tc.push_back(o.t_confirm);
        }
        if (!o.e_along.empty()) {
          pa.push_back(pct(o.e_along, 0.95));
          ma.push_back(pct(o.e_along, 1.0));
          pc.push_back(pct(o.e_across, 0.95));
          mc.push_back(pct(o.e_across, 1.0));
          py.push_back(pct(o.e_yaw, 0.95));
          my.push_back(pct(o.e_yaw, 1.0));
        }
      }
    }
  }
  std::printf("BENCH %d replays: confirmed %d (median after %.1f s, max %.1f s); runs with a jump %d (jumps %d; "
    "largest increase by one update %.3f m); fell back %d; unknown %d; runs with |err|/sigma > 3 %d (samples %ld of "
    "%ld: along %ld, across %ld, yaw %ld); after confirmation, worst run: along p95 %.1f max %.1f cm (moving p95 "
    "%.1f max %.1f cm), across p95 %.1f max %.1f mm, yaw p95 %.2f max %.2f deg; median run: along p95 %.1f cm "
    "(moving %.1f cm), across p95 %.1f mm, yaw p95 %.2f deg; ms median %.2f max %.2f\n", n, confirmed, pct(tc, 0.5),
    pct(tc, 1.0), jump_runs, jumps, pct(wj, 1.0), fell, unknown, b3_runs, b3, samples, b3a[0], b3a[1], b3a[2],
    100 * pct(pa, 1.0), 100 * pct(ma, 1.0), 100 * pct(mpa, 1.0), 100 * pct(mma, 1.0), 1000 * pct(pc, 1.0),
    1000 * pct(mc, 1.0), pct(py, 1.0), pct(my, 1.0), 100 * pct(pa, 0.5), 100 * pct(mpa, 0.5), 1000 * pct(pc, 0.5),
    pct(py, 0.5), pct(msall, 0.5), pct(msall, 1.0));
  std::printf("BENCH fits: %ld (frames %ld, search %ld = %.1f %%); fits above 3 sigma along %ld in %d runs (largest "
    "%.2f)\n", fits, frames, acqf, 100.0 * acqf / std::max(1L, frames), fb3, fb3_runs, fworst);
  return 0;
}

// realframe <dir> <rec> <frame> logged|replay [k v]: one frame of the recording in detail, with the prior and
// uncertainty the node had (logged) or this replay's (replay, start error as k v): every seed and refined
// fit against the truth, the winner and why, the profile, where its along information comes from, the
// tracking fit from the prior and from the truth.
int run_real_frame(const Course & c, const Recording & rec, long id, bool logged, RealConfig cfg)
{
  const RealFrame * fr = nullptr;
  for (const auto & f : rec.frames) {
    if (f.id == id) {
      fr = &f;
    }
  }
  if (fr == nullptr) {
    std::fprintf(stderr, "no frame %ld\n", id);
    return 1;
  }
  Pose2 truth;
  if (!at_time(rec.truth, fr->stamp, truth)) {
    std::fprintf(stderr, "no truth at the frame\n");
    return 1;
  }
  Pose2 prior = fr->prior;
  Uncertainty u = fr->u;
  if (!logged) {
    cfg.stop_after_frame = id;
    const RealOut o = real_replay(c, rec, cfg, false);
    if (!o.stopped) {
      std::fprintf(stderr, "the replay did not reach frame %ld\n", id);
      return 1;
    }
    prior = o.stop_prior;
    u = o.stop_u;
  }
  const MatchParams & mp = cfg.mp;
  const AcquireParams & ap = cfg.ap;
  const auto occ = occluded_points(fr->pts, c.occluders, prior, 0.198, 0.018, 0.05);
  std::vector<FloorPoint> used;
  for (std::size_t i = 0; i < fr->pts.size(); ++i) {
    if (!occ[i]) {
      used.push_back(fr->pts[i]);
    }
  }
  if (const char * fx = std::getenv("REAL_FIXTURE"); fx != nullptr) {
    // The frame as a unit test fixture: the poses, the matcher's map near the rover, the points used.
    std::FILE * f = std::fopen(fx, "w");
    if (f != nullptr) {
      std::fprintf(f, "# lane frame fixture (test/study_lane_start.cpp realframe, REAL_FIXTURE): frame %ld, %s prior "
        "(start error %.2f m along, %.2f m across, %.1f deg)\n", id, logged ? "logged" : "replay", cfg.err_along,
        cfg.err_across, cfg.err_yaw / kDeg);
      std::fprintf(f, "truth %.6f %.6f %.8f\nprior %.6f %.6f %.8f\nu %d %.6f %.6f %.8f\n", truth.x, truth.y, truth.yaw,
        prior.x, prior.y, prior.yaw, u.known ? 1 : 0, u.along, u.across, u.yaw);
      std::size_t ns = 0;
      for (const auto & g : c.lines) {
        if (std::min(std::hypot(g.ax - truth.x, g.ay - truth.y), std::hypot(g.bx - truth.x, g.by - truth.y)) < 4.0 ||
          std::hypot(0.5 * (g.ax + g.bx) - truth.x, 0.5 * (g.ay + g.by) - truth.y) < 4.0)
        {
          std::fprintf(f, "s %u %.5f %.5f %.5f %.5f\n", static_cast<unsigned>(g.paint), g.ax, g.ay, g.bx, g.by);
          ++ns;
        }
      }
      for (const auto & q : used) {
        std::fprintf(f, "p %.5f %.5f %u %.6e %.6e %.6e\n", q.x, q.y, static_cast<unsigned>(q.paint), q.cxx, q.cxy,
          q.cyy);
      }
      std::fclose(f);
      std::printf("fixture %s: %zu segments, %zu points\n", fx, ns, used.size());
    }
  }
  double pal, pac, pdy;
  errors(prior, truth, pal, pac, pdy);
  std::printf("frame %ld (t %.2f s after the first frame), %s prior: truth (%.4f, %.4f, %.3f deg), prior error "
    "(%.4f, %.4f, %.3f deg), u %s (%.4f, %.4f, %.3f deg); points %zu, used %zu\n", id,
    fr->stamp - rec.frames.front().stamp, logged ? "logged" : "replay", truth.x, truth.y, truth.yaw / kDeg, pal, pac,
    pdy / kDeg, u.known ? "known" : "unknown", u.along, u.across, u.yaw / kDeg, fr->pts.size(), used.size());
  if (fr->valid) {
    double al, ac, dy, sa, sc, sy;
    errors(fr->pose, truth, al, ac, dy);
    sigmas3(fr->cov, truth.yaw, sa, sc, sy);
    std::printf("  logged result: %s %s err (%.4f, %.4f, %.3f deg) sig (%.4f, %.4f, %.3f deg) matched %zu rms %.4f\n",
      fr->acq ? "acq" : "trk", fr->acquire.c_str(), al, ac, dy / kDeg, sa, sc, sy / kDeg, fr->matched, fr->rms);
  } else {
    std::printf("  logged result: no pose (%s)\n", fr->acquire.c_str());
  }
  std::vector<MatchResult> refined;
  std::vector<SearchSeed> seeds;
  const LocateResult res = locate(used, c.map, c.field, prior, u, mp, ap, &refined, &seeds);
  std::size_t um_truth = 0;
  const double c_truth = cost_at(used, c.map, truth, mp, &um_truth);
  std::printf("  search: %s, window (%.3f, %.3f, %.2f deg), candidates %zu, seeds %zu, refined %zu, solutions %zu, "
    "acquire %s; robust cost at the truth %.1f (%zu unmatched)\n", res.acquisition ? "acquisition" : "tracking",
    res.window_along, res.window_across, res.window_yaw / kDeg, res.candidates, res.seeds, res.refined,
    res.solutions, res.acquire.c_str(), c_truth, um_truth);
  for (std::size_t i = 0; i < refined.size(); ++i) {
    const auto & r = refined[i];
    double al, ac, dy, sa, sc, sy, sal, sac, sdy;
    errors(r.pose, truth, al, ac, dy);
    sigmas3(r.cov, truth.yaw, sa, sc, sy);
    std::size_t um = 0;
    const double cst = cost_at(used, c.map, r.pose, mp, &um);
    if (i < seeds.size()) {
      errors(seeds[i].pose, truth, sal, sac, sdy);
    } else {
      sal = sac = sdy = NAN;
    }
    std::printf("   %2zu seed score %.3f err (%+.3f, %+.3f, %+.2f) -> fit err (%+.4f, %+.4f, %+.3f deg) frac %.3f rms "
      "%.4f cost %.1f unmatched %zu conv %d sig along %.4f %s\n", i, i < seeds.size() ? seeds[i].score : NAN, sal, sac,
      sdy / kDeg, al, ac, dy / kDeg, static_cast<double>(r.inliers) / std::max<std::size_t>(1, r.points), r.rms_m, cst,
      um, r.converged ? 1 : 0, sa, r.valid ? "valid" : ("(" + r.reason + ")").c_str());
  }
  if (!res.fit.valid && res.acquire != "ambiguous") {
    std::printf("  no pose: %s\n", res.fit.reason.c_str());
  }
  {
    double al, ac, dy, sa, sc, sy;
    errors(res.fit.pose, truth, al, ac, dy);
    sigmas3(res.fit.cov, truth.yaw, sa, sc, sy);
    std::printf("  result: %s err (%+.4f, %+.4f, %+.3f deg) sig (%.4f, %.4f, %.3f deg) best frac %.3f second %.3f; "
      "profile lambda %.3e var %.3e steps %d widened %d; ridge %d\n", res.fit.valid ? "pose" : "none", al, ac, dy / kDeg,
      sa, sc, sy / kDeg, res.best_fraction, res.second_fraction, res.profile_lambda, res.profile_var,
      res.profile_steps, res.profile_widened ? 1 : 0, res.ridge ? 1 : 0);
  }
  // The winner among the refined fits (same pose) and the runner-up by the selection rule.
  int iw = -1;
  for (std::size_t i = 0; i < refined.size(); ++i) {
    if (std::hypot(refined[i].pose.x - res.fit.pose.x, refined[i].pose.y - res.fit.pose.y) < 1e-9 &&
      std::abs(refined[i].pose.yaw - res.fit.pose.yaw) < 1e-12)
    {
      iw = static_cast<int>(i);
      break;
    }
  }
  const MatchResult * win = iw >= 0 ? &refined[static_cast<std::size_t>(iw)] : nullptr;
  MatchResult trk;
  if (win == nullptr) {
    // tracking branch: the single fit from the prior
    trk = match_to_map(used, c.map, prior, mp);
    win = &trk;
  } else {
    // why it won against the closest-ranked other valid solution farther than its own sigma
    const double fw = static_cast<double>(win->inliers) / std::max<std::size_t>(1, win->points);
    for (std::size_t i = 0; i < refined.size(); ++i) {
      const auto & r = refined[i];
      if (static_cast<int>(i) == iw || !r.valid) {
        continue;
      }
      if (std::hypot(r.pose.x - win->pose.x, r.pose.y - win->pose.y) < 0.03) {
        continue;
      }
      const double fr2 = static_cast<double>(r.inliers) / std::max<std::size_t>(1, r.points);
      const char * why = std::abs(fw - fr2) > 0.02 ? "matched fraction" :
        (std::abs(win->rms_m - r.rms_m) > 0.002 ? "RMS" : "nearest the prior");
      double al, ac, dy;
      errors(r.pose, truth, al, ac, dy);
      std::printf("  winner %d against refined %zu (err along %+.3f): frac %.3f vs %.3f, rms %.4f vs %.4f -> by %s\n",
        iw, i, al, fw, fr2, win->rms_m, r.rms_m, why);
    }
  }
  // Where the winner's along information comes from: the weakest direction of its own covariance.
  {
    const auto & C = win->cov;
    double v[3] = {0.577, 0.577, 0.577};
    for (int it = 0; it < 100; ++it) {
      double w[3] = {0, 0, 0};
      for (int a = 0; a < 3; ++a) {
        for (int b = 0; b < 3; ++b) {
          w[a] += C[static_cast<std::size_t>(3 * a + b)] * v[b];
        }
      }
      const double nn = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
      for (int a = 0; a < 3; ++a) {
        v[a] = w[a] / nn;
      }
    }
    const Pose2 & p = win->pose;
    const double cy = std::cos(p.yaw), sy = std::sin(p.yaw);
    const double ct = std::cos(truth.yaw), st = std::sin(truth.yaw);
    const double s0 = mp.sigma_floor_m * mp.sigma_floor_m;
    struct Info {double info; std::size_t i; int seg; int seg_truth; double r, r_truth, w;};
    std::vector<Info> inf;
    double total = 0.0;
    std::size_t matched_truth_not_win = 0, matched_win_not_truth = 0;
    for (std::size_t i = 0; i < used.size(); ++i) {
      const FloorPoint & q = used[i];
      const double px = p.x + cy * q.x - sy * q.y, py = p.y + sy * q.x + cy * q.y;
      const double tx = truth.x + ct * q.x - st * q.y, ty = truth.y + st * q.x + ct * q.y;
      double d, dt;
      const int j = c.map.nearest(px, py, q.paint, mp.gate_m, &d);
      const int jt = c.map.nearest(tx, ty, q.paint, mp.gate_m, &dt);
      matched_truth_not_win += (jt >= 0 && j < 0) ? 1 : 0;
      matched_win_not_truth += (j >= 0 && jt < 0) ? 1 : 0;
      if (j < 0) {
        continue;
      }
      const Segment & sg = c.map.segments()[static_cast<std::size_t>(j)];
      const double L = std::hypot(sg.bx - sg.ax, sg.by - sg.ay);
      const double nx = -(sg.by - sg.ay) / L, ny = (sg.bx - sg.ax) / L;
      const double r = nx * (px - sg.ax) + ny * (py - sg.ay);
      const double nbx = cy * nx + sy * ny, nby = -sy * nx + cy * ny;
      const double var = s0 + nbx * nbx * q.cxx + 2.0 * nbx * nby * q.cxy + nby * nby * q.cyy;
      const double e = r / std::sqrt(var);
      const double w = std::abs(e) <= mp.huber_k ? 1.0 : mp.huber_k / std::abs(e);
      const double J[3] = {nx, ny, nx * -(py - p.y) + ny * (px - p.x)};
      const double ju = J[0] * v[0] + J[1] * v[1] + J[2] * v[2];
      const double info = w / var * ju * ju;
      double rt = NAN;
      if (jt >= 0) {
        const Segment & s2 = c.map.segments()[static_cast<std::size_t>(jt)];
        const double L2 = std::hypot(s2.bx - s2.ax, s2.by - s2.ay);
        rt = (-(s2.by - s2.ay) / L2) * (tx - s2.ax) + ((s2.bx - s2.ax) / L2) * (ty - s2.ay);
      }
      inf.push_back({info, i, j, jt, r, rt, w});
      total += info;
    }
    std::sort(inf.begin(), inf.end(), [](const Info & a, const Info & b) {return a.info > b.info;});
    // the paint as laid (lane map), to tell a map (chord) error from a detection error
    LineMap paint_map;
    paint_map.set(c.paint, 0.3);
    double cum = 0.0;
    int n80 = 0;
    for (const auto & x : inf) {
      cum += x.info;
      ++n80;
      if (cum >= 0.8 * total) {
        break;
      }
    }
    const double prior_info = 1.0 / (mp.prior_sigma_xy_m * mp.prior_sigma_xy_m) * (v[0] * v[0] + v[1] * v[1]) +
      1.0 / (mp.prior_sigma_yaw_rad * mp.prior_sigma_yaw_rad) * v[2] * v[2];
    std::printf("  winner's weakest direction (x, y, yaw) (%.3f, %.3f, %.3f), sigma there %.4f m; information from "
      "%zu matched points %.3e (+ weak prior %.3e); 80 %% from %d points; matched at the truth but not at the "
      "winner %zu, matched at the winner but not at the truth %zu\n", v[0], v[1], v[2],
      std::sqrt(std::max(0.0, C[0] * v[0] * v[0] + C[4] * v[1] * v[1] + C[8] * v[2] * v[2] + 2 * C[1] * v[0] * v[1] +
      2 * C[2] * v[0] * v[2] + 2 * C[5] * v[1] * v[2])), inf.size(), total, prior_info, n80,
      matched_truth_not_win, matched_win_not_truth);
    cum = 0.0;
    int shown = 0;
    for (const auto & x : inf) {
      cum += x.info;
      const FloorPoint & q = used[x.i];
      const Segment & sg = c.map.segments()[static_cast<std::size_t>(x.seg)];
      const double tx = truth.x + ct * q.x - st * q.y, ty = truth.y + st * q.x + ct * q.y;
      double dpaint = NAN;
      paint_map.nearest(tx, ty, q.paint, 0.3, &dpaint);
      const double sig_n = std::sqrt(s0 + q.cxx);   // rough: the point's sigma (x) plus the floor term
      std::printf("    share %.3f (cum %.3f) point (%.3f, %.3f) %s sigma~%.4f seg %d (%.2f,%.2f)-(%.2f,%.2f) r %+.4f w %.2f "
        "| at truth: seg %d r %+.4f, %.4f m from the paint as laid%s\n", x.info / total, cum / total, q.x, q.y,
        q.paint == 0 ? "white" : (q.paint == 1 ? "yellow" : "red"), sig_n, x.seg, sg.ax, sg.ay, sg.bx, sg.by, x.r, x.w,
        x.seg_truth, x.r_truth, dpaint, x.seg_truth == x.seg ? "" : "  OTHER SEGMENT");
      if (++shown >= 12 || cum >= 0.95 * total) {
        break;
      }
    }
  }
  std::size_t um_w = 0;
  const double c_win = cost_at(used, c.map, win->pose, mp, &um_w);
  std::printf("  robust cost: winner %.1f (%zu unmatched), truth %.1f (%zu unmatched); scale %.3f\n", c_win, um_w,
    c_truth, um_truth, win->cov_scale);
  // The tracking fit (single fit + profile) from the prior and from the truth.
  for (int k = 0; k < 2; ++k) {
    const Pose2 from = k == 0 ? prior : truth;
    const LocateResult tl = locate(used, c.map, c.field, from, Uncertainty{}, mp, ap);
    double al, ac, dy, sa, sc, sy;
    errors(tl.fit.pose, truth, al, ac, dy);
    sigmas3(tl.fit.cov, truth.yaw, sa, sc, sy);
    std::printf("  tracking fit from the %s: %s err (%+.4f, %+.4f, %+.3f deg) sig (%.4f, %.4f, %.3f deg) frac %.3f rms "
      "%.4f%s\n", k == 0 ? "prior" : "truth", tl.fit.valid ? "pose" : "none", al, ac, dy / kDeg, sa, sc, sy / kDeg,
      static_cast<double>(tl.fit.inliers) / std::max<std::size_t>(1, tl.fit.points), tl.fit.rms_m,
      tl.fit.valid ? "" : (" (" + tl.fit.reason + ")").c_str());
  }
  return 0;
}

// The fit's weakest direction (yaw at 1 m per rad) and the forward distance (base_link x) of the point with the
// most information in it.
double top_point_x(const std::vector<FloorPoint> & used, const LineMap & map, const MatchParams & mp,
  const MatchResult & fit, double * top_share = nullptr)
{
  const auto & C = fit.cov;
  double v[3] = {0.577, 0.577, 0.577};
  for (int it = 0; it < 100; ++it) {
    double w[3] = {0, 0, 0};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        w[a] += C[static_cast<std::size_t>(3 * a + b)] * v[b];
      }
    }
    const double nn = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (!(nn > 0.0)) {
      return NAN;
    }
    for (int a = 0; a < 3; ++a) {
      v[a] = w[a] / nn;
    }
  }
  const Pose2 & p = fit.pose;
  const double cy = std::cos(p.yaw), sy = std::sin(p.yaw), s0 = mp.sigma_floor_m * mp.sigma_floor_m;
  double best = -1.0, bx = NAN, total = 0.0;
  for (const auto & q : used) {
    const double px = p.x + cy * q.x - sy * q.y, py = p.y + sy * q.x + cy * q.y;
    double d;
    const int j = map.nearest(px, py, q.paint, mp.gate_m, &d);
    if (j < 0) {
      continue;
    }
    const Segment & sg = map.segments()[static_cast<std::size_t>(j)];
    const double L = std::hypot(sg.bx - sg.ax, sg.by - sg.ay);
    const double nx = -(sg.by - sg.ay) / L, ny = (sg.bx - sg.ax) / L;
    const double r = nx * (px - sg.ax) + ny * (py - sg.ay);
    const double nbx = cy * nx + sy * ny, nby = -sy * nx + cy * ny;
    const double var = s0 + nbx * nbx * q.cxx + 2.0 * nbx * nby * q.cxy + nby * nby * q.cyy;
    const double e = r / std::sqrt(var);
    const double w = std::abs(e) <= mp.huber_k ? 1.0 : mp.huber_k / std::abs(e);
    const double ju = nx * v[0] + ny * v[1] + (nx * -(py - p.y) + ny * (px - p.x)) * v[2];
    const double info = w / var * ju * ju;
    total += info;
    if (info > best) {
      best = info;
      bx = q.x;
    }
  }
  if (top_share != nullptr) {
    *top_share = total > 0.0 ? best / total : NAN;
  }
  return bx;
}

// realcal <dir> <rec[,rec...]> [k v]: every frame of the recordings through the search with the prior and
// uncertainty the node had (logged), the reported covariance against the truth: |error| / sigma per axis before
// (support and range limit off) and after (the given settings); the sigma along ratio; where sigma along first
// drops below 3 cm on the approach to the first junction (the arc of the left edge starts at x = 0.1, y = -1.6).
struct CalFit
{
  std::string rec;
  long id;
  bool acq;
  bool valid[2];
  double e[2][3], s[2][3];     // before / after: error (along, across, yaw rad), sigma
  double top3;                 // share of the 3 most informative points in the weakest direction (before)
  double top_x;                // forward distance of the most informative point (before's fit)
  double top1;                 // its share
  std::size_t n;
  double d_arc;                // 0.1 - truth x on the first leg, else NAN
};

int run_real_cal(const Course & c, const std::string & recs, const AcquireParams & ap)
{
  AcquireParams ap0 = ap;
  ap0.support_min_points = 0;
  ap0.support_share = 0.0;
  ap0.fit_max_x_m = 0.0;
  MatchParams mp;
  lane_synth::ViewMaker vm(c.paint, c.occluders);
  std::vector<CalFit> fits;
  std::size_t frames = 0, no_truth = 0, differ = 0, valid[2] = {0, 0};
  std::stringstream ss(recs);
  std::string rd;
  std::vector<std::string> names;
  while (std::getline(ss, rd, ',')) {
    Recording rec = load_recording(rd);
    const std::string name = rd.substr(rd.find_last_of('/') + 1);
    names.push_back(name);
    std::size_t filled = 0;
    for (auto & fr : rec.frames) {
      for (auto & q : fr.pts) {
        double u, v;
        if (q.cxx == 0.0f && q.cyy == 0.0f && vm.project(q.x, q.y, u, v)) {
          vm.covariance(u, v, q);
          ++filled;
        }
      }
    }
    if (filled > 0) {
      std::printf("  %s: covariances from the camera model for %zu points\n", name.c_str(), filled);
    }
    bool first_leg = true;
    for (const auto & fr : rec.frames) {
      ++frames;
      Pose2 truth;
      if (!at_time(rec.truth, fr.stamp, truth)) {
        ++no_truth;
        continue;
      }
      if (first_leg && (truth.x > 0.1 || truth.y > -1.9 || std::abs(truth.yaw) > 20 * kDeg)) {
        first_leg = false;
      }
      const auto occ = occluded_points(fr.pts, c.occluders, fr.prior, 0.198, 0.018, 0.05);
      std::vector<FloorPoint> used;
      for (std::size_t i = 0; i < fr.pts.size(); ++i) {
        if (!occ[i]) {
          used.push_back(fr.pts[i]);
        }
      }
      const LocateResult r[2] = {locate(used, c.map, c.field, fr.prior, fr.u, mp, ap0),
        locate(used, c.map, c.field, fr.prior, fr.u, mp, ap)};
      if (r[0].fit.valid != r[1].fit.valid || (r[0].fit.valid && (std::abs(r[0].fit.pose.x - r[1].fit.pose.x) > 1e-9 ||
        std::abs(r[0].fit.pose.y - r[1].fit.pose.y) > 1e-9)))
      {
        ++differ;
      }
      if (!r[0].fit.valid && !r[1].fit.valid) {
        continue;
      }
      CalFit f{};
      f.rec = name;
      f.id = fr.id;
      f.acq = r[0].acquisition;
      for (int k = 0; k < 2; ++k) {
        f.valid[k] = r[k].fit.valid;
        valid[k] += f.valid[k] ? 1 : 0;
        if (f.valid[k]) {
          errors(r[k].fit.pose, truth, f.e[k][0], f.e[k][1], f.e[k][2]);
          sigmas3(r[k].fit.cov, truth.yaw, f.s[k][0], f.s[k][1], f.s[k][2]);
        }
      }
      f.top3 = f.top1 = f.top_x = NAN;
      if (f.valid[0]) {
        // the 3 most informative points' share (before), for "well supported"
        f.top3 = support_covariance(used, c.map, mp, r[0].fit, 3).top_share;
        f.top_x = top_point_x(used, c.map, mp, r[0].fit, &f.top1);
      }
      f.n = used.size();
      f.d_arc = first_leg ? 0.1 - truth.x : NAN;
      fits.push_back(f);
    }
  }
  std::printf("frames %zu, without truth %zu, valid fits before %zu after %zu; pose or validity differs "
    "before/after %zu\n", frames, no_truth, valid[0], valid[1], differ);
  const char * ax[3] = {"along", "across", "yaw"};
  for (int k = 0; k < 2; ++k) {
    std::printf("CAL %s (n %zu):", k == 0 ? "before" : "after ", valid[k]);
    for (int a = 0; a < 3; ++a) {
      std::vector<double> z;
      int above = 0;
      for (const auto & f : fits) {
        if (!f.valid[k]) {
          continue;
        }
        const double rr = std::abs(f.e[k][a]) / std::max(1e-12, f.s[k][a]);
        z.push_back(rr);
        above += rr > 3.0 ? 1 : 0;
      }
      std::printf(" | %s p95 %.2f p99 %.2f max %.2f above 3: %d (%.2f %%)", ax[a], pct(z, 0.95), pct(z, 0.99),
        pct(z, 1.0), above, 100.0 * above / std::max<std::size_t>(1, valid[k]));
    }
    std::printf("\n");
  }
  for (const auto & nm : names) {
    int n[2] = {0, 0}, a3[2] = {0, 0}, acq = 0;
    for (const auto & f : fits) {
      if (f.rec != nm) {
        continue;
      }
      acq += f.acq ? 1 : 0;
      for (int k = 0; k < 2; ++k) {
        if (f.valid[k]) {
          ++n[k];
          a3[k] += std::abs(f.e[k][0]) > 3 * f.s[k][0] ? 1 : 0;
        }
      }
    }
    std::printf("  %s: fits before %d after %d (search %d), along above 3 sigma before %d after %d\n", nm.c_str(), n[0],
      n[1], acq, a3[0], a3[1]);
  }
  for (const auto & f : fits) {
    const double r0 = f.valid[0] ? std::abs(f.e[0][0]) / f.s[0][0] : NAN;
    const double r1 = f.valid[1] ? std::abs(f.e[1][0]) / f.s[1][0] : NAN;
    if (r0 > 3.0 || r1 > 3.0) {
      std::printf("  above: %s #%ld %s err along before %+.4f sigma %.4f (%.2f), after %+.4f sigma %.4f (%.2f); top "
        "point x %.2f share %.2f; top-3 share %.2f; points %zu\n", f.rec.c_str(), f.id, f.acq ? "acq" : "trk",
        f.e[0][0], f.s[0][0], r0, f.e[1][0], f.s[1][0], r1, f.top_x, f.top1, f.top3, f.n);
    }
  }
  std::vector<double> ratio_all, ratio_well, top3s;
  for (const auto & f : fits) {
    if (!f.valid[0] || !f.valid[1]) {
      continue;
    }
    const double rr = f.s[1][0] / std::max(1e-12, f.s[0][0]);
    ratio_all.push_back(rr);
    top3s.push_back(f.top3);
    if (f.top3 < 0.5) {
      ratio_well.push_back(rr);
    }
  }
  std::printf("sigma along after / before: all fits median %.3f p90 %.3f max %.3f (n %zu); well supported (3 most "
    "informative points carry < 50 %% of the weakest direction) median %.3f p90 %.3f (n %zu); top-3 share median "
    "%.2f p10 %.2f p90 %.2f\n", pct(ratio_all, 0.5), pct(ratio_all, 0.9), pct(ratio_all, 1.0), ratio_all.size(),
    pct(ratio_well, 0.5), pct(ratio_well, 0.9), ratio_well.size(), pct(top3s, 0.5), pct(top3s, 0.1),
    pct(top3s, 0.9));
  for (const auto & nm : names) {
    double d[2] = {NAN, NAN}, dmin = NAN;
    for (const auto & f : fits) {
      if (f.rec != nm || !std::isfinite(f.d_arc)) {
        continue;
      }
      dmin = std::isfinite(dmin) ? std::min(dmin, f.d_arc) : f.d_arc;
      for (int k = 0; k < 2; ++k) {
        if (!std::isfinite(d[k]) && f.valid[k] && f.s[k][0] < 0.03) {
          d[k] = f.d_arc;
        }
      }
    }
    std::printf("  %s: first fit with sigma along < 3 cm on the approach to the arc: before at %.2f m, after at "
      "%.2f m from the arc (closest on the leg %.2f m)\n", nm.c_str(), d[0], d[1], dmin);
  }
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s noise|basin|acquire|replay <dir> [args]\n", argv[0]);
    return 2;
  }
  const std::string mode = argv[1], dir = argv[2];
  const Course c = load(dir);
  if (mode == "noise") {
    return run_noise(c);
  }
  if (mode == "basin") {
    return run_basin(c);
  }
  if (mode == "at" && argc >= 13) {
    auto f = [&](int i) {return std::atof(argv[i]);};
    const Uncertainty unc{true, f(9), f(10), f(11) * kDeg};
    return run_at(c, Pose2{f(3), f(4), f(5) * kDeg}, f(6), f(7), f(8) * kDeg, unc, std::atoi(argv[12]),
      acquire_params(argc, argv, 13));
  }
  if (mode == "acquire") {
    const int draws = argc > 3 ? std::atoi(argv[3]) : 20;
    return run_acquire(c, draws, acquire_params(argc, argv, 4), true);
  }
  if (mode == "case") {
    return run_case(c, argv[3], std::atoi(argv[4]), std::atoi(argv[5]), acquire_params(argc, argv, 6));
  }
  if (mode == "diag") {
    return run_diag(c, argv[3], std::atoi(argv[4]), std::atof(argv[5]), acquire_params(argc, argv, 6));
  }
  if (mode == "replay") {
    return run_replay(c, dir, argc > 3 ? argv[3] : "all", acquire_params(argc, argv, 4));
  }
  if ((mode == "real" || mode == "realgrid") && argc >= 4) {
    const Recording rec = load_recording(argv[3]);
    const AcquireParams ap = acquire_params(argc, argv, 4);
    const RealConfig cfg = real_config(c, argc, argv, 4, ap);
    return mode == "real" ? run_real(c, rec, cfg) : run_real_grid(c, rec, cfg);
  }
  if (mode == "realcal" && argc >= 4) {
    return run_real_cal(c, argv[3], acquire_params(argc, argv, 4));
  }
  if (mode == "realframe" && argc >= 6) {
    Recording rec = load_recording(argv[3]);
    // A recording without covariances (the step-0 recorder): each point's covariance from the camera model at
    // its pixel, as the detector computes it (1 px).
    lane_synth::ViewMaker vm(c.paint, c.occluders);
    std::size_t filled = 0;
    for (auto & fr : rec.frames) {
      for (auto & q : fr.pts) {
        double u, v;
        if (q.cxx == 0.0f && q.cyy == 0.0f && vm.project(q.x, q.y, u, v)) {
          vm.covariance(u, v, q);
          ++filled;
        }
      }
    }
    if (filled > 0) {
      std::printf("covariances from the camera model for %zu points (the recording has none)\n", filled);
    }
    const AcquireParams ap = acquire_params(argc, argv, 6);
    const RealConfig cfg = real_config(c, argc, argv, 6, ap);
    return run_real_frame(c, rec, std::atol(argv[4]), std::string(argv[5]) == "logged", cfg);
  }
  std::fprintf(stderr, "unknown mode %s\n", mode.c_str());
  return 2;
}
