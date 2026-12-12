#include "ackermann_nav2_bringup/blind_zone_hold.hpp"

#include <algorithm>
#include <cmath>

namespace ackermann_nav2_bringup
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kRadToDeg = 180.0 / M_PI;
// Stamps going back by more than this reset the state (a simulator restart, a replayed log).
constexpr double kBackwardsResetS = 1.0;
}  // namespace

BlindZoneHold::BlindZoneHold(const BlindZoneHoldParams & params)
: params_(params)
{
}

void BlindZoneHold::setParams(const BlindZoneHoldParams & params)
{
  params_ = params;
  if (!params_.enabled) {
    for (auto & ray : rays_) {
      ray.held = false;
      ray.held_range = kNaN;
    }
  }
}

void BlindZoneHold::reset()
{
  rays_.clear();
  have_scan_ = false;
}

BlindZoneHold::Reading BlindZoneHold::classify(float r, const ScanGeometry & g) const
{
  if (std::isnan(r)) {
    return Reading::kBlind;
  }
  if (std::isinf(r)) {
    return r > 0.0f ? Reading::kFree : Reading::kBlind;
  }
  if (r < g.range_min) {
    return Reading::kBlind;
  }
  if (r > g.range_max) {
    return Reading::kFree;
  }
  return Reading::kValid;
}

double BlindZoneHold::bearing(std::size_t i) const
{
  return geometry_.angle_min + static_cast<double>(i) * geometry_.angle_increment;
}

std::size_t BlindZoneHold::gapRays() const
{
  const double inc_deg = std::abs(geometry_.angle_increment) * kRadToDeg;
  if (!(inc_deg > 0.0)) {
    return 1;
  }
  // A small tolerance so that a gap of exactly join_gap_deg counts.
  const auto k = static_cast<std::size_t>(std::floor(params_.join_gap_deg / inc_deg + 1e-9));
  return std::max<std::size_t>(1, k);
}

std::vector<HeldGroup> BlindZoneHold::groups(const std::vector<bool> & member) const
{
  std::vector<HeldGroup> out;
  const std::size_t k = gapRays();
  std::size_t last_member = 0;
  bool open = false;
  for (std::size_t i = 0; i < member.size(); ++i) {
    if (!member[i]) {
      continue;
    }
    const auto & ray = rays_[i];
    const double b = bearing(i) * kRadToDeg;
    if (!open || i - last_member > k) {
      HeldGroup g;
      g.first = i;
      g.bearing_min_deg = b;
      g.range_min_m = ray.held_range;
      g.range_max_m = ray.held_range;
      g.run_start_s = ray.run_start_s;
      out.push_back(g);
      open = true;
    }
    auto & g = out.back();
    g.last = i;
    g.bearing_max_deg = b;
    g.range_min_m = std::min(g.range_min_m, ray.held_range);
    g.range_max_m = std::max(g.range_max_m, ray.held_range);
    g.run_start_s = std::min(g.run_start_s, ray.run_start_s);
    ++g.rays;
    last_member = i;
  }
  for (auto & g : out) {
    if (g.bearing_min_deg > g.bearing_max_deg) {   // negative angle increment
      std::swap(g.bearing_min_deg, g.bearing_max_deg);
    }
  }
  return out;
}

std::vector<HeldGroup> BlindZoneHold::heldGroups() const
{
  std::vector<bool> member(rays_.size(), false);
  for (std::size_t i = 0; i < rays_.size(); ++i) {
    member[i] = rays_[i].held;
  }
  return groups(member);
}

BlindZoneHoldResult BlindZoneHold::update(
  double stamp_s, const std::vector<float> & ranges, const ScanGeometry & geometry)
{
  BlindZoneHoldResult result;
  const std::size_t n = ranges.size();
  result.held.assign(n, std::numeric_limits<float>::quiet_NaN());

  const bool new_geometry = rays_.size() != n ||
    geometry.angle_min != geometry_.angle_min ||
    geometry.angle_increment != geometry_.angle_increment ||
    geometry.range_min != geometry_.range_min || geometry.range_max != geometry_.range_max;
  if (have_scan_ && (new_geometry || stamp_s < last_stamp_s_ - kBackwardsResetS)) {
    reset();
    result.reset = true;
  }
  if (!have_scan_) {
    geometry_ = geometry;
    rays_.assign(n, Ray{});
  }
  const bool first_scan = !have_scan_;
  have_scan_ = true;
  last_stamp_s_ = stamp_s;

  // 1. Readings: a ray that reads valid or free is evidence; a held one is released at once.
  std::vector<bool> timed_out_now(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    auto & ray = rays_[i];
    switch (classify(ranges[i], geometry_)) {
      case Reading::kValid:
      case Reading::kFree:
        if (ray.held) {
          ++result.released_by_view;
        }
        ray.held = false;
        ray.held_range = kNaN;
        ray.blind = false;
        ray.timed_out = false;
        // +inf (nothing within range) also ends the last near reading.
        ray.last_valid_range = std::isfinite(ranges[i]) && ranges[i] <= geometry_.range_max ?
          static_cast<double>(ranges[i]) : std::numeric_limits<double>::infinity();
        ray.last_valid_s = stamp_s;
        break;
      case Reading::kBlind:
        if (!ray.blind) {
          ray.blind = true;
          // Blind in the first scan: since when is unknown, so as old as can be.
          ray.blind_since_s = first_scan ? -std::numeric_limits<double>::infinity() : stamp_s;
        }
        break;
    }
  }

  // 2. Runs older than the timeout are released whatever their rays read.
  for (std::size_t i = 0; i < n; ++i) {
    auto & ray = rays_[i];
    if (ray.held && stamp_s - ray.run_start_s >= params_.hold_timeout_s) {
      timed_out_now[i] = true;
    }
  }
  result.timed_out_groups = groups(timed_out_now);
  for (std::size_t i = 0; i < n; ++i) {
    if (timed_out_now[i]) {
      rays_[i].held = false;
      rays_[i].held_range = kNaN;
      rays_[i].timed_out = true;   // never joins again before it has read valid or free
    }
  }

  if (!params_.enabled) {
    for (auto & ray : rays_) {
      ray.held = false;
      ray.held_range = kNaN;
    }
    return result;
  }

  // 3. Starts: turned blind in this scan, last seen near along the axis, shortly before.
  std::vector<bool> started_now(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    auto & ray = rays_[i];
    if (!ray.blind || ray.held || ray.timed_out || ray.blind_since_s != stamp_s) {
      continue;
    }
    if (!std::isfinite(ray.last_valid_range) ||
      stamp_s - ray.last_valid_s > params_.start_window_s)
    {
      continue;
    }
    const double axial = ray.last_valid_range * std::cos(bearing(i));
    if (axial < params_.near_distance_m) {
      ray.held = true;
      ray.held_range = ray.last_valid_range;
      ray.run_start_s = stamp_s;
      started_now[i] = true;
      ++result.started;
    }
  }

  // 4. Joins: blind rays next to a held ray that turned blind no earlier than the window before
  // that run started. Swept in both directions until nothing changes, so a run spreads over a
  // whole object in one scan.
  const std::size_t k = gapRays();
  auto try_join = [&](std::size_t j) -> bool {
      auto & ray = rays_[j];
      if (!ray.blind || ray.held || ray.timed_out) {
        return false;
      }
      const Ray * best = nullptr;
      std::size_t best_d = k + 1;
      const std::size_t lo = j >= k ? j - k : 0;
      const std::size_t hi = std::min(n - 1, j + k);
      for (std::size_t i = lo; i <= hi; ++i) {
        if (i == j || !rays_[i].held) {
          continue;
        }
        const std::size_t d = i > j ? i - j : j - i;
        const auto & cand = rays_[i];
        if (ray.blind_since_s < cand.run_start_s - params_.start_window_s) {
          continue;
        }
        if (best == nullptr || d < best_d || (d == best_d && cand.held_range < best->held_range)) {
          best = &cand;
          best_d = d;
        }
      }
      if (best == nullptr) {
        return false;
      }
      ray.held = true;
      ray.held_range = best->held_range;
      ray.run_start_s = best->run_start_s;
      ++result.joined;
      return true;
    };
  for (bool changed = true; changed && n > 0; ) {
    changed = false;
    for (std::size_t j = 0; j < n; ++j) {
      changed = try_join(j) || changed;
    }
    for (std::size_t j = n; j-- > 0; ) {
      changed = try_join(j) || changed;
    }
  }

  // 5. Output, and the groups that started now (for the node's log).
  for (std::size_t i = 0; i < n; ++i) {
    if (rays_[i].held) {
      result.held[i] = static_cast<float>(rays_[i].held_range);
      ++result.held_count;
    }
  }
  if (result.started > 0) {
    for (const auto & g : heldGroups()) {
      bool any = false;
      for (std::size_t i = g.first; i <= g.last && !any; ++i) {
        any = started_now[i];
      }
      if (any) {
        result.started_groups.push_back(g);
      }
    }
  }
  return result;
}

}  // namespace ackermann_nav2_bringup
