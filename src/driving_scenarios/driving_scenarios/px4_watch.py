"""Watches on PX4 while the rover is armed (pure: no ROS; the runner feeds them).

Health: PX4's failsafe flags (px4_msgs/FailsafeFlags on /fmu/out/failsafe_flags) and
vehicle_status. A failure that keeps PX4 from driving ends the scenario.

Drive response: the commanded speed (/cmd_vel, after collision_monitor, what the drive mode
gets) is at least a minimum while base_link's true speed stays below a stand-still speed for
a time: the rover does not drive although it is told to.
"""

from typing import Any, Dict, List, Optional, Tuple

# Failsafe flags that end a scenario while the rover is armed, and why each one keeps PX4
# from driving. vehicle_status.failsafe covers the rest: PX4 sets it when it takes an action
# other than a warning (hold, return, land, disarm, terminate), which includes the drive
# mode's own requirements (mode_req_*) no longer being met.
HEALTH_FLAGS = {
    'battery_unhealthy': (
        'battery_status missing or faulty. Once armed longer than COM_SPOOLUP_TIME PX4 only '
        'warns about it (failsafe.cpp), so nothing else reports it; the battery simulator is '
        'one of the timer-driven PX4 modules that stopped with the rover controller on '
        '2026-12-10 (actuator outputs gone, the rover never moved)'),
    'fd_motor_failure': (
        'the failure detector found a motor failure; PX4 acts on it as COM_ACT_FAIL_ACT says, '
        'which can be a warning only'),
    'fd_esc_arming_failure': 'an ESC did not arm: no drive',
    'fd_critical_failure': (
        'attitude limit exceeded or an external trigger; with the flight termination circuit '
        'breaker set (CBRK_FLIGHTTERM) PX4 only warns'),
}

# Set all the time in a session without RC, GCS, offboard link and mission (from the start
# in the simulator's PX4 log of 2026-12-10); PX4's parameters decide whether they matter, and
# when they do, vehicle_status.failsafe says so. Not named as a reason a pre-flight check failed.
ALWAYS_SET_IN_SIM = ('auto_mission_missing', 'offboard_control_signal_lost', 'manual_control_signal_lost',
                     'gcs_connection_lost')


def health_failures(failsafe: bool, flags: Optional[Dict[str, Any]]) -> List[str]:
    """What keeps PX4 from driving: vehicle_status.failsafe and the HEALTH_FLAGS that are set."""
    out = ['vehicle_status.failsafe'] if failsafe else []
    if flags:
        out += [k for k in HEALTH_FLAGS if flags.get(k)]
    return out


def set_flags(flags: Optional[Dict[str, Any]]) -> Tuple[List[str], List[str]]:
    """The flags that are set (bool flags that are true, battery_warning above none): those to
    name as the reason, and those set all the time in the simulator."""
    if not flags:
        return [], []
    on = []
    for k, v in flags.items():
        if k == 'battery_warning':
            if v:
                on.append(f'battery_warning={int(v)}')
        elif isinstance(v, bool) and v:
            on.append(k)
    named = [k for k in on if k not in ALWAYS_SET_IN_SIM]
    return named, [k for k in on if k in ALWAYS_SET_IN_SIM]


class DriveWatch:
    """The drive does not respond: the commanded speed is at least min_cmd_mps in magnitude
    while base_link's true speed stays below still_mps for still_s of sim time.

    Only a fresh command counts (received within fresh_wall_s of wall time): when the
    controller stops publishing, its last value is no command. A command below min_cmd_mps
    (a planned stop, the controller's stop before an obstacle, a recovery's Wait, the
    smoother's ramp down to zero) never counts, so standing then never trips the watch."""

    def __init__(self, min_cmd_mps: float, still_mps: float, still_s: float, fresh_wall_s: float):
        self.min_cmd_mps = min_cmd_mps
        self.still_mps = still_mps
        self.still_s = still_s
        self.fresh_wall_s = fresh_wall_s
        self.since: Optional[float] = None     # sim t the condition began to hold
        self.cmd_min = 0.0                      # smallest commanded magnitude since then

    def reset(self):
        self.since = None

    def update(self, t: float, true_speed: float, cmd: Optional[float], cmd_age_wall_s: Optional[float]
               ) -> Optional[str]:
        """Feed one sample; the reason when the watch trips, else None."""
        fresh = cmd is not None and cmd_age_wall_s is not None and cmd_age_wall_s <= self.fresh_wall_s
        commanded = abs(cmd) if fresh else 0.0
        if commanded < self.min_cmd_mps or true_speed >= self.still_mps:
            self.since = None
            return None
        if self.since is None:
            self.since, self.cmd_min = t, commanded
        else:
            self.cmd_min = min(self.cmd_min, commanded)
        if t - self.since >= self.still_s - 1e-9:
            return (f'the drive does not respond: commanded {self.cmd_min:.2f} m/s for {self.still_s:g} s, '
                    'rover still')
        return None
