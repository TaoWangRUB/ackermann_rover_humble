// Replay of recorded scans through the blind-zone hold (BlindZoneHold), for the change's
// acceptance on recordings (no ROS). Built with the tests, not installed.
//
// Input (text): first line "geometry ANGLE_MIN ANGLE_INCREMENT RANGE_MIN RANGE_MAX N", then one
// line per scan: "STAMP R0 R1 ... R(N-1)" with nan, inf, -inf as such.
// Output (text, stdout): per scan "S STAMP held H started S joined J released_by_view R us T",
// then "G ..." per group held after the scan, "T ..." per group released by the timeout, and
// "H STAMP i:range ..." with the held rays.
// Usage: blind_zone_replay FILE [near_distance_m start_window_s join_gap_deg hold_timeout_s]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "ackermann_nav2_bringup/blind_zone_hold.hpp"

using ackermann_nav2_bringup::BlindZoneHold;
using ackermann_nav2_bringup::BlindZoneHoldParams;
using ackermann_nav2_bringup::HeldGroup;
using ackermann_nav2_bringup::ScanGeometry;

namespace
{
float parse(const std::string & s)
{
  if (s == "nan") {return std::numeric_limits<float>::quiet_NaN();}
  if (s == "inf") {return std::numeric_limits<float>::infinity();}
  if (s == "-inf") {return -std::numeric_limits<float>::infinity();}
  return std::strtof(s.c_str(), nullptr);
}

void printGroup(const char * tag, double stamp, const HeldGroup & g)
{
  std::printf(
    "%s %.3f rays %zu idx %zu..%zu bearing %+.2f..%+.2f range %.3f..%.3f run_start %.3f\n",
    tag, stamp, g.rays, g.first, g.last, g.bearing_min_deg, g.bearing_max_deg, g.range_min_m,
    g.range_max_m, g.run_start_s);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: blind_zone_replay FILE [near start_window join_gap_deg timeout]\n";
    return 2;
  }
  BlindZoneHoldParams p;
  if (argc >= 6) {
    p.near_distance_m = std::atof(argv[2]);
    p.start_window_s = std::atof(argv[3]);
    p.join_gap_deg = std::atof(argv[4]);
    p.hold_timeout_s = std::atof(argv[5]);
  }
  std::ifstream in(argv[1]);
  std::string line, word;
  ScanGeometry g;
  std::size_t n = 0;
  if (!std::getline(in, line)) {return 2;}
  {
    std::istringstream ss(line);
    ss >> word >> g.angle_min >> g.angle_increment >> g.range_min >> g.range_max >> n;
  }
  std::printf(
    "# params near %.3f window %.3f gap %.3f timeout %.1f; %zu rays\n", p.near_distance_m,
    p.start_window_s, p.join_gap_deg, p.hold_timeout_s, n);
  BlindZoneHold hold(p);
  std::vector<float> ranges;
  double total_us = 0.0, max_us = 0.0;
  std::size_t scans = 0;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    double stamp = 0.0;
    ss >> stamp;
    ranges.clear();
    while (ss >> word) {ranges.push_back(parse(word));}
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = hold.update(stamp, ranges, g);
    const double us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - t0).count();
    total_us += us;
    max_us = std::max(max_us, us);
    ++scans;
    std::printf(
      "S %.3f held %zu started %zu joined %zu released_by_view %zu us %.1f%s\n", stamp,
      r.held_count, r.started, r.joined, r.released_by_view, us, r.reset ? " RESET" : "");
    for (const auto & grp : r.timed_out_groups) {printGroup("T", stamp, grp);}
    if (r.held_count > 0) {
      for (const auto & grp : hold.heldGroups()) {printGroup("G", stamp, grp);}
      std::printf("H %.3f", stamp);
      for (std::size_t i = 0; i < r.held.size(); ++i) {
        if (std::isfinite(r.held[i])) {std::printf(" %zu:%.4f", i, r.held[i]);}
      }
      std::printf("\n");
    }
  }
  std::printf(
    "# %zu scans, rule time per scan mean %.1f us, max %.1f us\n", scans,
    scans ? total_us / scans : 0.0, max_us);
  return 0;
}
