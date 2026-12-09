# What the rover was given about the place it drives in (a course's lanes,
# stop lines, parking bays, markers and named places), published by ego_probe
# on /monitor/ego_semantic_map and sent by telemetry_publisher as
# rover/health/ego_semantic_map. Outlines in the map's own fixed frame, taken
# from a visualization_msgs/MarkerArray (ego.semantic_map_topic). Sent when it
# arrives or changes and again every ego.semantic_map_period_s; each EgoState
# carries base_link's pose in frame_id (semantic_map_*). Same fields as
# EgoSemanticMap in proto/rover_health.proto.
uint32 id                 # checksum of frame_id and the shapes, never 0: same map, same id
int64 timestamp           # Unix ms, when this message was sent
string source_topic       # e.g. "/semantic_map/markers"
string frame_id           # the map's fixed frame, e.g. "course"
EgoSemanticShape[] shapes
