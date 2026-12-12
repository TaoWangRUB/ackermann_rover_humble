## ADDED Requirements

### Requirement: Simulated odometry drift
`odom_tf_relay` SHALL offer the test setting `sim_odom_drift` (string, empty = off): `"<scale>,<yaw_deg_per_m>"` makes the relayed odometry of an input already in the base frame (the simulation) drift as a VIO does, each step of the exact pose driven again with its length times the scale and its heading change plus `yaw_deg_per_m` per metre of its length, for the pose (x, y, yaw; z, roll and pitch unchanged), the TF and the twist alike. Inputs in a sensor frame (the real T265) SHALL not be changed.

#### Scenario: Off
- **WHEN** `sim_odom_drift` is empty
- **THEN** the relayed odometry SHALL be the input as before

#### Scenario: Heading drift per metre
- **WHEN** the setting is `1,0.3` and the rover drives 4 m straight
- **THEN** the relayed heading SHALL be 1.2 deg off and no further drift SHALL build up while the rover stands
