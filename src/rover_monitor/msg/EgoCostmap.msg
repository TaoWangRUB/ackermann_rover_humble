# The costmap around the rover for the Control Center's ego view, published by
# ego_probe on /monitor/ego_costmap and sent by telemetry_publisher as
# rover/health/ego_costmap. It stays in its own frame (Nav2's local costmap is
# in "odom"): each EgoState carries base_link's pose in that frame, so the page
# places the costmap under the rover at the ego view's rate, not the costmap's.
int32 seq
int64 timestamp           # Unix ms
string source_topic       # e.g. "/local_costmap/costmap"
string frame_id           # the costmap's frame, e.g. "odom"
float32 resolution        # [m] per cell, after merging cells (ego.costmap_downsample)
uint32 width              # cells along frame_id's x
uint32 height             # cells along frame_id's y
float32 origin_x          # [m] the outer corner of cell (0, 0) in frame_id
float32 origin_y
float32 origin_yaw        # [rad]
int32 age_ms              # since Nav2 last changed the costmap (full grid or patch)

# "zlib-classes-1": zlib (RFC 1950) of one byte per cell, row by row from
# cell (0, 0), x fastest. 0 free, 1 near an obstacle (some cost), 2 too close
# (inscribed: the rover's centre here would touch an obstacle), 3 obstacle
# (lethal), 4 unknown.
string encoding
uint8[] cells
