#include "ackermann_nav2_bringup/course_position_status.hpp"

#include <cstdio>

namespace ackermann_nav2_bringup
{

namespace
{

std::string seconds(double s)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f", s);
  return buf;
}

std::string withDetail(const std::string & head, const CourseStatus & status)
{
  return status.detail.empty() ? head : head + ": " + status.detail;
}

}  // namespace

CourseStatus parseCourseStatus(const std::string & text)
{
  CourseStatus out;
  std::size_t i = 0;
  while (i < text.size()) {
    // detail is the last key; its text may hold ';'.
    if (text.compare(i, 7, "detail=") == 0) {
      out.detail = text.substr(i + 7);
      out.fields["detail"] = out.detail;
      break;
    }
    std::size_t j = text.find(';', i);
    if (j == std::string::npos) {
      j = text.size();
    }
    const std::string item = text.substr(i, j - i);
    const std::size_t eq = item.find('=');
    if (eq != std::string::npos && eq > 0) {
      out.fields[item.substr(0, eq)] = item.substr(eq + 1);
    }
    i = j + 1;
  }
  return out;
}

CoursePositionDecision decideCoursePosition(
  bool have_status, const CourseStatus & status, double age_s, double max_age_s,
  double waited_s, const std::string & topic)
{
  CoursePositionDecision d;
  if (!have_status) {
    d.error_code = kCoursePositionNoStatus;
    d.reason = "no course position status on " + topic + " (none received in " + seconds(waited_s) + " s)";
    return d;
  }
  if (age_s > max_age_s) {
    d.error_code = kCoursePositionNoStatus;
    d.reason = "no course position status for " + seconds(age_s) + " s (on " + topic + ", at most " +
      seconds(max_age_s) + " s allowed)";
    return d;
  }
  if (status.has("position")) {
    const std::string p = status.get("position");
    if (p == "confirmed") {
      d.confirmed = true;
      return d;
    }
    if (p == "unconfirmed") {
      d.error_code = kCoursePositionUnconfirmed;
      d.reason = withDetail("course position unconfirmed", status);
    } else if (p == "unknown") {
      d.error_code = kCoursePositionUnknown;
      d.reason = withDetail("course position unknown", status);
    } else {
      d.error_code = kCoursePositionUnknown;
      d.reason = withDetail("course position '" + p + "' (not confirmed)", status);
    }
    return d;
  }
  // Marker-only mode (no position filter): the marker fit is the position.
  if (status.get("state") == "initialised") {
    d.confirmed = true;
    return d;
  }
  d.error_code = kCoursePositionUnknown;
  d.reason = withDetail("course position unknown", status);
  return d;
}

}  // namespace ackermann_nav2_bringup
