# One reason why the rover is not ready, or a warning, in plain words for an
# operator who does not know how the rover is built.
# Mirrors ReadinessItem in proto/rover_health.proto.
string code      # stable id: "BATTERY", "PX4_LINK", "TOO_DARK", ...
string severity  # "blocker" | "warning" | "starting"
string part      # the part to check: "Battery", "Depth camera", ...
string message   # what is wrong
string action    # what the operator can do; empty when nothing
bool healing     # the rover is working on this itself
