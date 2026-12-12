## ADDED Requirements

### Requirement: An object that goes blind close in front of the camera keeps blocking
Nav2 (`nav2_bringup.launch.py`, every profile, composed and not) SHALL run `blind_zone_hold`,
which reads `/scan` and publishes, for every scan, `/scan_blind_zone_hold`: a LaserScan with the
scan's header, angles and range limits that carries a range only on held rays and NaN elsewhere.
A ray SHALL start being held when it turns blind (NaN, -inf or below range_min) and its last valid
reading, at most `start_window_s` (0.20 s) before, was nearer than `near_distance_m` (0.40 m) along
the camera's axis; it SHALL be held at that reading. A blind ray within `join_gap_deg` (0.5 deg) of
a held ray that turned blind no earlier than `start_window_s` before that ray's run started SHALL
be held at the neighbour's range. A ray that was blind before SHALL NOT be held. A held ray SHALL be
released as soon as it reads a valid range or +inf. A run held longer than `hold_timeout_s` (30 s)
SHALL be released with a WARN naming its bearings and the time. Both costmaps' obstacle layers
SHALL take `/scan_blind_zone_hold` as a marking-only source beside `/scan`, and the collision
monitor SHALL take it as a second scan source. `/scan` SHALL NOT be changed. With `enabled` false
nothing SHALL be held and the node SHALL keep publishing.

#### Scenario: A walker moves on inside the blind zone
- **WHEN** a walker seen 0.32 m in front of the camera turns blind and moves sideways while its rays stay blind
- **THEN** its bearings SHALL be held at about 0.32 m, the held bearings SHALL follow it, and the bearings it has left SHALL be released as the camera sees them again

#### Scenario: Natural NaN is not an obstacle
- **WHEN** rays are NaN from the start (an empty bin, a black surface) or an object 0.6 m away turns NaN
- **THEN** no ray SHALL be held

#### Scenario: Seen again
- **WHEN** a held ray reads a valid range or +inf
- **THEN** it SHALL be released in that scan

#### Scenario: Timeout
- **WHEN** a run's rays stay blind for `hold_timeout_s`
- **THEN** the run SHALL be released with a WARN and its rays SHALL NOT be held again before they read valid

#### Scenario: The node stops
- **WHEN** `/scan_blind_zone_hold` is not published for the collision monitor's `source_timeout`
- **THEN** the collision monitor SHALL stop the rover
