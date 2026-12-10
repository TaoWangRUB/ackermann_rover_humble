#include "course_map/course_pose_file.hpp"

#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

namespace course_map
{

namespace
{

void set_error(std::string * error, const std::string & text)
{
  if (error != nullptr) {
    *error = text;
  }
}

std::string quoted(const std::string & s)
{
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out + "\"";
}

std::string trim(const std::string & s)
{
  const auto a = s.find_first_not_of(" \t\r");
  if (a == std::string::npos) {
    return "";
  }
  const auto b = s.find_last_not_of(" \t\r");
  return s.substr(a, b - a + 1);
}

// A YAML scalar as written by write_pose_file: plain or double-quoted.
bool unquote(const std::string & v, std::string & out)
{
  if (v.size() >= 2 && v.front() == '"' && v.back() == '"') {
    out.clear();
    for (std::size_t i = 1; i + 1 < v.size(); ++i) {
      if (v[i] == '\\' && i + 2 < v.size()) {
        ++i;
      }
      out += v[i];
    }
    return true;
  }
  if (!v.empty() && (v.front() == '"' || v.back() == '"')) {
    return false;
  }
  out = v;
  return true;
}

bool number(const std::string & text, double & out)
{
  if (text.empty()) {
    return false;
  }
  char * end = nullptr;
  errno = 0;
  out = std::strtod(text.c_str(), &end);
  return errno == 0 && end != nullptr && *end == '\0' && std::isfinite(out);
}

std::string num(double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.6f", v);
  return buf;
}

uint64_t fnv(const std::string & s, uint64_t h)
{
  for (const unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ULL;
  }
  return h;
}

}  // namespace

bool write_pose_file(const std::string & path, const RememberedPose & p, std::string * error)
{
  namespace fs = std::filesystem;
  if (path.empty()) {
    set_error(error, "no pose file path");
    return false;
  }
  std::error_code ec;
  const fs::path target(path);
  if (target.has_parent_path()) {
    fs::create_directories(target.parent_path(), ec);
    if (ec) {
      set_error(error, "cannot create " + target.parent_path().string() + ": " + ec.message());
      return false;
    }
  }
  const std::string tmp = path + ".tmp." + std::to_string(::getpid());
  {
    std::ofstream f(tmp, std::ios::trunc);
    if (!f) {
      set_error(error, "cannot write " + tmp + ": " + std::strerror(errno));
      return false;
    }
    f << "# Remembered course position (course_localizer): written when the position was\n"
      << "# confirmed and the rover stood still. Read at the next start (course_start remembered).\n"
      << "format: " << p.format << "\n"
      << "course: " << quoted(p.course) << "\n"
      << "map_hash: " << quoted(p.map_hash) << "\n"
      << "x: " << num(p.x) << "\n"
      << "y: " << num(p.y) << "\n"
      << "yaw_deg: " << num(p.yaw_deg) << "\n"
      << "sigma_along_m: " << num(p.sigma_along_m) << "\n"
      << "sigma_across_m: " << num(p.sigma_across_m) << "\n"
      << "sigma_yaw_deg: " << num(p.sigma_yaw_deg) << "\n"
      << "wall_time: " << quoted(p.wall_time) << "\n";
    f.flush();
    if (!f) {
      set_error(error, "cannot write " + tmp);
      std::remove(tmp.c_str());
      return false;
    }
  }
  if (std::rename(tmp.c_str(), path.c_str()) != 0) {
    set_error(error, "cannot rename " + tmp + " to " + path + ": " + std::strerror(errno));
    std::remove(tmp.c_str());
    return false;
  }
  return true;
}

bool read_pose_file(
  const std::string & path, const std::string & course, const std::string & map_hash, RememberedPose & out,
  std::string * error)
{
  std::ifstream f(path);
  if (!f) {
    set_error(error, "no pose file " + path);
    return false;
  }
  std::map<std::string, std::string> kv;
  std::string line;
  int n = 0;
  while (std::getline(f, line)) {
    ++n;
    const std::string t = trim(line);
    if (t.empty() || t[0] == '#') {
      continue;
    }
    const auto colon = t.find(':');
    if (colon == std::string::npos) {
      set_error(error, path + " line " + std::to_string(n) + ": not 'key: value'");
      return false;
    }
    std::string value;
    if (!unquote(trim(t.substr(colon + 1)), value)) {
      set_error(error, path + " line " + std::to_string(n) + ": bad quoting");
      return false;
    }
    kv[trim(t.substr(0, colon))] = value;
  }
  RememberedPose p;
  for (const char * key : {"format", "course", "map_hash", "x", "y", "yaw_deg", "sigma_along_m",
      "sigma_across_m", "sigma_yaw_deg", "wall_time"})
  {
    if (kv.find(key) == kv.end()) {
      set_error(error, path + ": no " + key);
      return false;
    }
  }
  double v[7];
  const char * nums[7] = {"x", "y", "yaw_deg", "sigma_along_m", "sigma_across_m", "sigma_yaw_deg", "format"};
  for (int i = 0; i < 7; ++i) {
    if (!number(kv[nums[i]], v[i])) {
      set_error(error, path + ": " + nums[i] + " is not a number ('" + kv[nums[i]] + "')");
      return false;
    }
  }
  if (v[6] != static_cast<double>(kPoseFileFormat)) {
    set_error(error, path + ": format " + kv["format"] + ", this node reads " + std::to_string(kPoseFileFormat));
    return false;
  }
  if (v[3] < 0.0 || v[4] < 0.0 || v[5] < 0.0) {
    set_error(error, path + ": negative sigma");
    return false;
  }
  p.format = kPoseFileFormat;
  p.course = kv["course"];
  p.map_hash = kv["map_hash"];
  p.x = v[0];
  p.y = v[1];
  p.yaw_deg = v[2];
  p.sigma_along_m = v[3];
  p.sigma_across_m = v[4];
  p.sigma_yaw_deg = v[5];
  p.wall_time = kv["wall_time"];
  if (p.course != course) {
    set_error(error, path + ": course '" + p.course + "', this is '" + course + "'");
    return false;
  }
  if (p.map_hash != map_hash) {
    set_error(error, path + ": lane map " + p.map_hash + ", this node holds " + map_hash +
      " (the course was changed)");
    return false;
  }
  out = p;
  return true;
}

std::string lane_map_hash(
  const std::vector<std::string> & kinds, const std::vector<std::string> & labels,
  const std::vector<int64_t> & rgb, const std::vector<double> & widths,
  const std::vector<int64_t> & point_counts, const std::vector<double> & xy)
{
  uint64_t h = 14695981039346656037ULL;
  auto add = [&h](const std::string & s) {h = fnv(s + "\x1f", h);};
  char buf[64];
  add("kinds");
  for (const auto & k : kinds) {add(k);}
  add("labels");
  for (const auto & k : labels) {add(k);}
  add("rgb");
  for (const auto v : rgb) {add(std::to_string(v));}
  add("widths");
  for (const auto v : widths) {
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    add(buf);
  }
  add("counts");
  for (const auto v : point_counts) {add(std::to_string(v));}
  add("xy");
  for (const auto v : xy) {
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    add(buf);
  }
  std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
  return buf;
}

void remembered_prior(
  const RememberedPose & p, double min_sigma_xy_m, double min_sigma_yaw_rad, Transform2 & base, Mat3 & cov)
{
  constexpr double kDeg = M_PI / 180.0;
  base = Transform2{p.x, p.y, std::remainder(p.yaw_deg * kDeg, 2.0 * M_PI)};
  cov = cov_from_rover_sigmas(std::max(p.sigma_along_m, min_sigma_xy_m), std::max(p.sigma_across_m, min_sigma_xy_m),
    std::max(p.sigma_yaw_deg * kDeg, min_sigma_yaw_rad), base.yaw);
}

std::string utc_now_iso8601()
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buf;
}

}  // namespace course_map
