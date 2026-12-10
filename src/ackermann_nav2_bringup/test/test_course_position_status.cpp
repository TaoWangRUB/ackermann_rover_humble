// The course position status as course_localizer writes it, and the decision of
// CoursePositionConfirmed: confirmed -> go; unconfirmed, unknown, stale, never received -> refuse
// with the right code and reason; marker-only status (no position) -> the state decides.
#include <gtest/gtest.h>

#include <string>

#include "ackermann_nav2_bringup/course_position_status.hpp"

using ackermann_nav2_bringup::CoursePositionDecision;
using ackermann_nav2_bringup::decideCoursePosition;
using ackermann_nav2_bringup::parseCourseStatus;

namespace
{

// Statuses of course_localizer, copied from the simulator (2026-12-10) and shortened.
const char * kConfirmed =
  "state=initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;max_error_m=0.000;"
  "baseline_m=0.00;x=-3.512;y=0.876;yaw_deg=-19.88;lane=on;lane_accepted=123;lane_rejected=0;"
  "lane_m2=0.41;position=confirmed;source=place;sigma_along_m=0.101;sigma_across_m=0.002;"
  "sigma_yaw_deg=0.09;support_share=1.00/20;lane_same_view=122;detail=lines confirm the place";
const char * kUnconfirmed =
  "state=not_initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;x=-3.5;y=0.9;yaw_deg=-20.0;lane=on;position=unconfirmed;"
  "source=place;sigma_along_m=0.100;sigma_across_m=0.100;sigma_yaw_deg=10.00;support_share=;"
  "lane_same_view=0;detail=prior from place start; waiting for 5 lane poses";
const char * kUnknown =
  "state=not_initialised;markers_used=0;ids=;seen=1,2;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;lane=on;position=unknown;source=none;sigma_along_m=;"
  "sigma_across_m=;sigma_yaw_deg=;support_share=;lane_same_view=0;detail=waiting for markers; "
  "markers: fewer than 2 markers";
const char * kMarkersInitialised =
  "state=initialised;markers_used=2;ids=1,2;seen=1,2;unknown=;rejected=;rms_m=0.004;"
  "max_error_m=0.005;baseline_m=0.90;x=0.5;y=-0.2;yaw_deg=10.00;detail=fit valid";
const char * kMarkersNotInitialised =
  "state=not_initialised;markers_used=0;ids=;seen=1;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;detail=fewer than 2 markers";

CoursePositionDecision decide(const char * text, double age = 0.5, double max_age = 3.0)
{
  return decideCoursePosition(true, parseCourseStatus(text), age, max_age, 10.0, "/status");
}

}  // namespace

TEST(CourseStatus, ParsesFieldsAndDetailWithSemicolons)
{
  const auto s = parseCourseStatus(kUnknown);
  EXPECT_EQ(s.get("state"), "not_initialised");
  EXPECT_EQ(s.get("position"), "unknown");
  EXPECT_EQ(s.get("seen"), "1,2");
  EXPECT_EQ(s.get("sigma_along_m"), "");
  EXPECT_TRUE(s.has("sigma_along_m"));
  EXPECT_FALSE(s.has("x"));
  EXPECT_EQ(s.detail, "waiting for markers; markers: fewer than 2 markers");
  // Keys inside the detail text are not fields.
  EXPECT_FALSE(s.has(" markers: fewer than 2 markers"));
  EXPECT_FALSE(parseCourseStatus(kMarkersInitialised).has("position"));
  EXPECT_EQ(parseCourseStatus("").fields.size(), 0u);
  EXPECT_EQ(parseCourseStatus("detail=a;b=c").detail, "a;b=c");
}

TEST(CoursePositionDecision, ConfirmedGoes)
{
  const auto d = decide(kConfirmed);
  EXPECT_TRUE(d.confirmed);
  EXPECT_EQ(d.error_code, 0);
  EXPECT_TRUE(d.reason.empty());
}

TEST(CoursePositionDecision, UnconfirmedIsRefusedWithTheDetail)
{
  const auto d = decide(kUnconfirmed);
  EXPECT_FALSE(d.confirmed);
  EXPECT_EQ(d.error_code, ackermann_nav2_bringup::kCoursePositionUnconfirmed);
  EXPECT_EQ(d.reason, "course position unconfirmed: prior from place start; waiting for 5 lane poses");
}

TEST(CoursePositionDecision, UnknownIsRefused)
{
  const auto d = decide(kUnknown);
  EXPECT_FALSE(d.confirmed);
  EXPECT_EQ(d.error_code, ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(d.reason.rfind("course position unknown: waiting for markers", 0), 0u) << d.reason;
}

TEST(CoursePositionDecision, StaleStatusIsRefusedEvenIfConfirmed)
{
  const auto d = decide(kConfirmed, 4.2, 3.0);
  EXPECT_FALSE(d.confirmed);
  EXPECT_EQ(d.error_code, ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_EQ(d.reason, "no course position status for 4.2 s (on /status, at most 3.0 s allowed)");
  EXPECT_TRUE(decide(kConfirmed, 3.0, 3.0).confirmed);   // at the limit: still fresh
}

TEST(CoursePositionDecision, NeverReceivedIsRefused)
{
  const auto d = decideCoursePosition(false, {}, 0.0, 3.0, 12.34, "/course_localizer/status");
  EXPECT_FALSE(d.confirmed);
  EXPECT_EQ(d.error_code, ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_EQ(d.reason, "no course position status on /course_localizer/status (none received in 12.3 s)");
}

TEST(CoursePositionDecision, MarkerOnlyStatusWithoutPositionFollowsTheState)
{
  EXPECT_TRUE(decide(kMarkersInitialised).confirmed);
  const auto d = decide(kMarkersNotInitialised);
  EXPECT_FALSE(d.confirmed);
  EXPECT_EQ(d.error_code, ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(d.reason, "course position unknown: fewer than 2 markers");
}

TEST(CoursePositionDecision, PositionWinsOverState)
{
  // With the position filter, state=initialised is the same as confirmed; a status that says
  // initialised but unconfirmed (never sent) is still refused: the position decides.
  const auto d = decide("state=initialised;position=unconfirmed;detail=x");
  EXPECT_FALSE(d.confirmed);
  EXPECT_EQ(d.error_code, ackermann_nav2_bringup::kCoursePositionUnconfirmed);
  // An unexpected position value is refused as unknown.
  const auto e = decide("state=initialised;position=lost;detail=y");
  EXPECT_FALSE(e.confirmed);
  EXPECT_EQ(e.error_code, ackermann_nav2_bringup::kCoursePositionUnknown);
}

TEST(CoursePositionDecision, CodesCollideWithNoNav2Code)
{
  // Nav2 1.3.11 action error codes start at 100 (FollowPath); docking's 1-5 are feedback states.
  for (int c : {ackermann_nav2_bringup::kCoursePositionUnconfirmed,
      ackermann_nav2_bringup::kCoursePositionUnknown, ackermann_nav2_bringup::kCoursePositionNoStatus})
  {
    EXPECT_GT(c, 5);
    EXPECT_LT(c, 100);
  }
}
