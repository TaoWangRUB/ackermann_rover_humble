## MODIFIED Requirements

### Requirement: Costmap configuration
The system SHALL maintain a global costmap (static layer from `/map`, obstacle layer from
`/scan`, inflation) and a local costmap (8 m x 8 m rolling window in `odom`, 0.05 m cells,
obstacle layer from `/scan`, inflation radius 0.10 m, robot radius 0.22 m). The local costmap
SHALL take `/scan`, which is one plane, with the flat `nav2_costmap_2d::ObstacleLayer` (marking
up to 2.5 m, clearing up to 3.0 m) and SHALL NOT use a `VoxelLayer` for it: a scan ray SHALL
clear every cell it crosses, whatever the height of the scan plane was when the cell was marked.

#### Scenario: Obstacle detection
- **WHEN** the scan shows an obstacle within 2.5 m
- **THEN** the local costmap's obstacle layer SHALL mark its cells lethal and the inflation layer SHALL raise the cost within 0.10 m of them

#### Scenario: An obstacle that has gone is cleared
- **WHEN** an obstacle that the rover stopped for is taken away while it stays in the scan's field of view, and it was marked while the rover pitched in braking
- **THEN** the next scans SHALL clear its cells and the rover SHALL drive on

#### Scenario: The scan layer stays flat
- **WHEN** `nav2_params.yaml` or `nav2_params_rpp.yaml` is loaded
- **THEN** the only local costmap layer with an observation source SHALL be an `ObstacleLayer` whose source `/scan` marks and clears
