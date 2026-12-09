## ADDED Requirements

### Requirement: Marker detection settings slot
The RTAB-Map launch SHALL take `marker_params_file`, a parameter file merged after the Jetson profile and before `extra_rtabmap_params_file`. Its default SHALL be the empty stub, which changes no parameter.

#### Scenario: Course marker settings
- **WHEN** `marker_params_file` names the settings generated from a course
- **THEN** RTAB-Map SHALL detect the course's markers and register them as landmarks in its graph (position only), and a setting in `extra_rtabmap_params_file` SHALL still override them
