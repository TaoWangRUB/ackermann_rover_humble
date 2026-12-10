## ADDED Requirements

### Requirement: Lane camera silence ends the confirmation
With lane poses on (`lane_pose_topic` set), `course_localizer` SHALL turn a confirmed position into `unconfirmed` when, for more than `lane_silent_s` (default 2.0 s, on the node's clock, simulated time in the simulator; 0 switches the rule off), no lane frame arrived and, with markers in use (`use_markers`), no valid marker fit either. A lane frame SHALL be a lane pose handed to the tracker (at its image stamp) or a new frame in the lane node's status (`frames` counter, at reception), whatever its outcome: a frame without a pose (no line in view) SHALL NOT count as silence. The detail SHALL be `no longer backed: no lane frame for <x> s (lane camera or lane node silent)`, with markers in use `no lane frame and no marker fit for <x> s (lane camera or lane node silent)`, followed by the usual "not yet backed" text of an unconfirmed position. The covariance SHALL NOT be widened. The rule SHALL be checked on every tracker call, the odometry tick included, so that it acts while no lane message arrives and while the rover stands. It SHALL only act on a confirmed position; an unconfirmed position SHALL be confirmed again only by the existing rules (`confirm_min_lane_poses` accepted lane poses since the change, or a valid marker fit). The status format SHALL be unchanged.

#### Scenario: Lane node silent while driving
- **WHEN** the position is confirmed and no lane frame arrives while the rover drives at 0.3 m/s
- **THEN** the position SHALL still be confirmed after 1.9 s and SHALL be unconfirmed after 2.1 s with the detail `no longer backed: no lane frame for 2.1 s (lane camera or lane node silent)`, and the rover's sigmas SHALL be those the filter has without the rule

#### Scenario: Lane node silent at a standstill
- **WHEN** the position is confirmed, the rover stands and the lane node sends nothing
- **THEN** the status SHALL say `position=unconfirmed` and `state=not_initialised` with that detail within `lane_silent_s` plus one status period, and a lane goal sent then SHALL be refused by the Nav2 guard with code 91 and the detail in `error_msg`

#### Scenario: No line in view
- **WHEN** the position is confirmed and the lane node keeps sending frames without a pose (too few points for a fit) while the rover drives 1.5 m
- **THEN** the position SHALL stay confirmed

#### Scenario: Marker fits while the lane node is silent
- **WHEN** markers are in use, the position is confirmed and the lane node is silent while valid marker fits arrive at least every `lane_silent_s`
- **THEN** the position SHALL stay confirmed, and SHALL become unconfirmed with the detail `no longer backed: no lane frame and no marker fit for <x> s (lane camera or lane node silent)` once the fits stop for more than `lane_silent_s` as well

#### Scenario: Lane frames come back
- **WHEN** the position became unconfirmed by the rule and the lane node sends frames again
- **THEN** frames alone SHALL NOT confirm it, and the fifth accepted lane pose after the change SHALL confirm it

#### Scenario: Rule off
- **WHEN** `lane_silent_s` is 0 and no lane frame arrives for 60 s
- **THEN** the rule SHALL NOT change the position
