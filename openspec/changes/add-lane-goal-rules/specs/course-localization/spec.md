## ADDED Requirements

### Requirement: Fused minus fit at the base
With lane poses on, the localizer's status SHALL report how far the fused course position moved the rover from where the marker fit puts it as `fused_minus_fit_along_m` and `fused_minus_fit_across_m`: base_frame's position through the fused `course -> map` minus its position through the fit, both with the newest `map -> odom -> base_frame`, along and across the fused heading of base_frame, and `fused_minus_fit_yaw_deg` as before. The two distances SHALL be empty without a valid fit or without `odom -> base_frame`. The keys `fused_minus_fit_x_m` and `fused_minus_fit_y_m` SHALL no longer be sent.

#### Scenario: Fit turned about the rover
- **WHEN** the fit puts the rover where it is with a heading 2 deg off, and the lines correct the heading
- **THEN** along and across SHALL be within 4 mm of zero although the two `course -> map` transforms are more than 3 cm apart, and `fused_minus_fit_yaw_deg` SHALL be about -2

### Requirement: Stop error at base_link
`lane_deviation.py` SHALL measure Gazebo's true pose of the rover's base_link (the rear axle centre, the rover model's frame; a non-zero offset of the link `<model>/base_link` in pose/info SHALL be applied) and say so in its output. With `--goal X Y YAW_DEG` (course frame) it SHALL report where base_link stood when it ended: `stop_error_along_m` (past the goal positive) and `stop_error_across_m` (left of the goal heading positive) along and across the goal heading, and `stop_error_yaw_deg`, in its table and in its RESULT line.

#### Scenario: Stopped short and to the right
- **WHEN** the rover stands 5 cm short of a goal heading west and 5 cm to the right of it
- **THEN** `stop_error_along_m` SHALL be -0.05 and `stop_error_across_m` -0.05
