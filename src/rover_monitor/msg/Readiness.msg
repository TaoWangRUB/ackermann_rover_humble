# The rover's own verdict on whether it can be armed from the Control Center,
# with the reasons. Mirrors Readiness in proto/rover_health.proto.
string state                       # "STARTING" | "READY" | "ARMED" | "CHECK" | "RECOVERING"
bool ready_to_arm                  # state == "READY"
rover_monitor/ReadinessItem[] items
string drive_mode                  # mode the rover selects by itself, e.g. "RoverManual"; empty when unknown
string drive_mode_state            # "off" | "waiting" | "selecting" | "active" | "rc" | "operator" | "armed" | "failed"; empty when nothing is reported
string drive_mode_detail           # plain words, may be empty
string supervisor_state            # "off" | "watching" | "acting" | "gave_up" | "paused" | "dry-run"
bool bench_mode                    # battery and darkness are warnings instead of blockers
