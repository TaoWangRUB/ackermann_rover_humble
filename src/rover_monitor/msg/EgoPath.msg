# A path for the Control Center's ego view: thinned out, in base_link at the
# time of the EgoState that carries it.
float32[] x               # [m], forward
float32[] y               # [m], left
# "ok"            the latest path, in base_link
# "none"          no path, or the latest is older than the probe's limit
# "no_transform"  there is a path, but its frame cannot be placed yet
string status
int32 age_ms              # since the path arrived; -1 when none ever did
string frame_id           # the path's own frame, e.g. "map" or "odom"
