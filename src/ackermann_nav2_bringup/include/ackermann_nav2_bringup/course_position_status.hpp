// Is the rover's position on the course confirmed? Parsing of course_localizer's status and the
// decision of the behaviour tree condition CoursePositionConfirmed. No ROS dependencies: the
// condition node (plugins/course_position_confirmed_condition.cpp) and the unit tests use the
// same functions.
//
// The status (std_msgs/String on /course_localizer/status, format in the header comment of
// course_map's src/course_localizer.cpp) is "key=value;key=value;...;detail=<text>", detail
// last (its text may hold ';'). The keys used here:
//   state     initialised | not_initialised (with the position filter: initialised only while
//             the position is confirmed)
//   position  unknown | unconfirmed | confirmed; only while the position filter runs (lane
//             poses on, or a start without markers); missing in the marker-only mode
//   detail    why the state is what it is (text for the operator)
#ifndef ACKERMANN_NAV2_BRINGUP__COURSE_POSITION_STATUS_HPP_
#define ACKERMANN_NAV2_BRINGUP__COURSE_POSITION_STATUS_HPP_

#include <cstdint>
#include <map>
#include <string>

namespace ackermann_nav2_bringup
{

/// Error codes of CoursePositionConfirmed in the NavigateToPose result. Below 100, where no Nav2
/// action has error codes (Nav2 1.3.11: FollowPath 100-107, ComputePathToPose 2xx, ... ,
/// ComputeRoute 400-407, behaviours 7xx, docking 9xx). bt_navigator reports the lowest non-zero
/// code of its error_code_names, so a refusal for the course position wins over a code another
/// node left on the blackboard earlier in the same goal: it is the reason the goal ended.
enum CoursePositionErrorCode : uint16_t
{
  kCoursePositionNone = 0,
  kCoursePositionUnconfirmed = 91,   ///< position=unconfirmed
  kCoursePositionUnknown = 92,       ///< position=unknown, or not initialised without position
  kCoursePositionNoStatus = 93,      ///< no status received, or the newest is older than max_age_s
};

/// The fields of one status message. detail is everything after "detail=".
struct CourseStatus
{
  std::map<std::string, std::string> fields;
  std::string detail;
  bool has(const std::string & key) const {return fields.count(key) > 0;}
  std::string get(const std::string & key) const
  {
    const auto it = fields.find(key);
    return it == fields.end() ? std::string() : it->second;
  }
};

/// Splits "k=v;k=v;...;detail=..." into fields; detail takes the rest of the text.
CourseStatus parseCourseStatus(const std::string & text);

struct CoursePositionDecision
{
  bool confirmed{false};
  uint16_t error_code{kCoursePositionNone};
  std::string reason;   ///< empty when confirmed
};

/// The decision for the newest status.
///   have_status  a status has been received
///   age_s        age of the newest status (ignored without one)
///   waited_s     time since the condition started listening (for the message without a status)
/// Confirmed when the newest status is at most max_age_s old and says position=confirmed, or has
/// no position value (marker-only mode, no position filter) and state=initialised.
CoursePositionDecision decideCoursePosition(
  bool have_status, const CourseStatus & status, double age_s, double max_age_s,
  double waited_s, const std::string & topic);

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__COURSE_POSITION_STATUS_HPP_
