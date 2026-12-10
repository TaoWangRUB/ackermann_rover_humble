"""The PX4 watches on their own: which failsafe flags end a run, which name a refused arm, and
when the drive response watch trips (and when it must not)."""

from fakes import HEALTHY_FLAGS
from driving_scenarios.px4_watch import ALWAYS_SET_IN_SIM, HEALTH_FLAGS, DriveWatch, health_failures, set_flags


def flags(**changes):
    return dict(HEALTHY_FLAGS, **changes)


# -- health ------------------------------------------------------------------------------

def test_a_healthy_simulator_has_no_health_failure():
    # No RC, GCS, offboard link or mission: those flags are set all the time and do not count.
    assert all(HEALTHY_FLAGS[k] for k in ALWAYS_SET_IN_SIM)
    assert health_failures(False, HEALTHY_FLAGS) == []
    assert health_failures(False, None) == []


def test_each_health_flag_counts():
    for k in HEALTH_FLAGS:
        assert health_failures(False, flags(**{k: True})) == [k]
    assert health_failures(False, flags(battery_unhealthy=True, fd_motor_failure=True)) == [
        'battery_unhealthy', 'fd_motor_failure']


def test_vehicle_status_failsafe_counts():
    assert health_failures(True, HEALTHY_FLAGS) == ['vehicle_status.failsafe']
    assert health_failures(True, flags(battery_unhealthy=True)) == ['vehicle_status.failsafe', 'battery_unhealthy']


def test_estimator_flags_alone_do_not_count():
    # PX4 decides from the mode's requirements whether they matter; when they do it sets
    # vehicle_status.failsafe. A hall without GPS has no global position all the time.
    assert health_failures(False, flags(global_position_invalid=True, local_position_invalid=True)) == []


def test_set_flags_name_the_reason_and_keep_the_simulator_ones_apart():
    named, always = set_flags(flags(battery_unhealthy=True, battery_warning=2))
    assert named == ['battery_warning=2', 'battery_unhealthy']
    assert always == list(ALWAYS_SET_IN_SIM)
    assert set_flags(HEALTHY_FLAGS)[0] == []
    assert set_flags(None) == ([], [])


# -- the drive response --------------------------------------------------------------------

def watch():
    return DriveWatch(min_cmd_mps=0.1, still_mps=0.02, still_s=2.0, fresh_wall_s=0.5)


def feed(w, seconds, speed, cmd, age=0.05, t0=0.0, dt=0.05):
    """Samples every dt sim s; returns the first reason, or None."""
    n = int(round(seconds / dt))
    for i in range(n + 1):
        r = w.update(t0 + i * dt, speed, cmd, age)
        if r:
            return r
    return None


def test_trips_when_told_to_drive_and_still():
    w = watch()
    assert feed(w, 1.9, 0.0, 0.30) is None
    assert w.update(2.0, 0.0, 0.30, 0.05) == 'the drive does not respond: commanded 0.30 m/s for 2 s, rover still'


def test_backward_commands_count_too():
    # The recoveries' BackUp drives at -0.15 m/s.
    assert feed(watch(), 2.0, 0.0, -0.15) == 'the drive does not respond: commanded 0.15 m/s for 2 s, rover still'


def test_a_healthy_start_does_not_trip():
    # The simulator's drive answers in about 0.25 s; the clock starts again once the rover moves.
    w = watch()
    assert feed(w, 0.3, 0.0, 0.30) is None
    assert feed(w, 5.0, 0.25, 0.30, t0=0.35) is None
    assert w.since is None


def test_standing_without_a_drive_command_never_trips():
    w = watch()
    # A planned stop, a stand_still trigger, the recoveries' Wait: the command is zero.
    assert feed(w, 60.0, 0.0, 0.0) is None
    # The controller's stop before a box: the smoother ramps the command down while the rover
    # brakes, then zero while it stands.
    ramp = [0.30, 0.25, 0.18, 0.12, 0.06, 0.0]
    for i, c in enumerate(ramp):
        assert w.update(60.0 + i * 0.05, 0.30 - i * 0.05, c, 0.05) is None
    assert feed(w, 30.0, 0.0, 0.0, t0=61.0) is None
    # Commands below the drive mode's dead band (0.05 m/s) and up to the minimum do not count.
    assert feed(w, 30.0, 0.0, 0.08, t0=100.0) is None
    assert feed(w, 30.0, 0.0, None, age=None, t0=140.0) is None


def test_a_stale_command_is_no_command():
    # The controller stopped publishing; its last value (0.30) is half a second old or more.
    assert feed(watch(), 10.0, 0.0, 0.30, age=0.6) is None


def test_the_smallest_command_is_reported():
    w = watch()
    assert feed(w, 1.0, 0.0, 0.30) is None
    assert feed(w, 1.0, 0.0, 0.12, t0=1.05) == 'the drive does not respond: commanded 0.12 m/s for 2 s, rover still'
