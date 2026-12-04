# The rover's motion state for the Control Center's ego view, published by
# ego_probe on /monitor/ego and sent by telemetry_publisher as
# rover/health/ego. Positions are in base_link (x forward, y left, metres,
# origin at the rear axle) at the time of the message.
int32 seq
int64 timestamp           # Unix ms
string base_frame

# Commanded velocity: the last message on cmd_topic. Valid while younger than
# ego.cmd_timeout_s; the values are the last command either way.
bool cmd_valid
float32 cmd_vx            # [m/s] forward positive
float32 cmd_wz            # [rad/s] left (counter-clockwise) positive
int32 cmd_age_ms          # -1 when no command ever arrived
string cmd_topic

# Measured velocity: the odometry twist in base_link (odom_topic).
bool odom_valid
float32 odom_vx
float32 odom_vy
float32 odom_wz
int32 odom_age_ms
string odom_topic

# map -> base_link, when SLAM gives a map position.
bool map_valid
float32 map_x
float32 map_y
float32 map_yaw           # [rad]

EgoPath global_plan       # Nav2 planner
EgoPath local_plan        # Nav2 controller's chosen trajectory

# The end of the global plan, while the plan is shown.
bool goal_valid
float32 goal_x
float32 goal_y
float32 goal_yaw          # [rad] in base_link

EgoGeometry geometry

# base_link in the costmap's frame (EgoCostmap, /monitor/ego_costmap), to
# place the latest costmap under the rover. costmap_frame is empty while no
# costmap has arrived.
bool costmap_pose_valid
string costmap_frame
float32 costmap_x         # [m]
float32 costmap_y
float32 costmap_yaw       # [rad]

# base_link in the odometry frame (ego.odom_frame). Continuous, unlike the map
# pose: the page keeps the driven trail in it and can draw its view in it.
# odom_frame is always set; the pose is invalid while the lookup fails.
bool odom_pose_valid
string odom_frame
float32 odom_pose_x       # [m]
float32 odom_pose_y
float32 odom_pose_yaw     # [rad]
