// The lane route's path made to end at the goal's projection on the lane. No ROS dependencies:
// the behaviour tree node EndPathAtGoal (plugins/end_path_at_goal_action.cpp) and the unit tests
// use the same function.
//
// The route server ends a route at the graph node nearest the goal (nodes about 0.25 m apart),
// so where the rover stops depended on which node that was: for a goal midway between two nodes
// the stop moved by a node spacing between runs. Here the path ends at the goal's projection on
// the path instead:
//   - projection onto the last tail_m of the path: the path is cut there;
//   - beyond the path's end: the path is extended straight along its last heading up to the
//     projection, by at most max_extension_m, with poses at the path's spacing.
// The last pose is the projection point with the path's heading there (the goal's yaw is not
// used: the rover stops along the lane). Left as it is (with the reason) when the path has fewer
// than two poses (or no length), when the goal's projection lies before the tail, or when the goal
// is more than max_goal_offset_m from the tail or its straight continuation.
#ifndef ACKERMANN_NAV2_BRINGUP__END_PATH_AT_GOAL_HPP_
#define ACKERMANN_NAV2_BRINGUP__END_PATH_AT_GOAL_HPP_

#include <string>
#include <vector>

namespace ackermann_nav2_bringup
{

struct PathPose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct EndAtGoalParams
{
  double tail_m{0.6};             ///< the goal is projected onto this last part of the path
  double max_extension_m{0.3};    ///< longest straight extension beyond the path's end
  double max_goal_offset_m{0.5};  ///< farther than this from the tail: path left as it is
};

enum class EndAtGoalOutcome
{
  kCut,             ///< the path ends at the projection on its tail (possibly its old end)
  kExtended,        ///< extended straight up to the projection
  kExtendedCapped,  ///< the projection lies farther beyond the end than max_extension_m
  kTooFewPoses,     ///< fewer than two poses or no length: unchanged
  kGoalBeforeTail,  ///< the goal's projection lies before the last tail_m: unchanged
  kGoalTooFar,      ///< the goal is more than max_goal_offset_m from the tail: unchanged
};

const char * toString(EndAtGoalOutcome o);

struct EndAtGoalResult
{
  EndAtGoalOutcome outcome{EndAtGoalOutcome::kTooFewPoses};
  std::vector<PathPose> path;    ///< the new path (a copy of the input when not applied)
  double goal_offset_m{0.0};     ///< distance of the goal from its projection
  double length_change_m{0.0};   ///< + extension, - cut, 0 unchanged
  bool applied() const
  {
    return outcome == EndAtGoalOutcome::kCut || outcome == EndAtGoalOutcome::kExtended ||
           outcome == EndAtGoalOutcome::kExtendedCapped;
  }
};

/// The path ending at the goal (gx, gy) in the path's frame, see the header comment.
EndAtGoalResult endPathAtGoal(
  const std::vector<PathPose> & path, double gx, double gy, const EndAtGoalParams & params);

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__END_PATH_AT_GOAL_HPP_
