bool connected
bool armed
bool armable
int32 nav_state
string nav_state_label
float32 battery_voltage_v
float32 battery_current_a
float32 battery_remaining_pct
int32 heartbeat_age_ms
int32 error_code
string error_msg
int64 timestamp
float32 cpu_load_pct
float32 ram_usage_pct
# A remote control transmitter is on and PX4 receives it. False also when PX4
# does not report it (no failsafe flags yet, or they stopped coming).
bool rc_connected
# armed, armable and nav_state come from a recent PX4 vehicle status. False
# before the first one and when they stopped coming: the values are then old.
bool status_valid
# The battery fields come from a recent PX4 battery status.
bool battery_valid
# PX4-side reasons that can explain armable == false in the current mode, from
# the failsafe flags (see rover_monitor/px4_preflight.hpp): "RC_SIGNAL",
# "POSITION", "ATTITUDE", "PX4_BATTERY", "ESC", "MODE_NOT_RESPONDING".
string[] preflight_codes
