"""Conditions and triggers: any group, all conditions; each condition; events fire once;
the stand-still clock restarts when the rover moves."""

from driving_scenarios.scenario import AT_ONCE, Condition, Event, Action
from driving_scenarios.triggers import (EventState, Snapshot, StandStillClock, condition_true, trigger_true)


def snap(**kw):
    base = dict(elapsed_s=0.0, traveled_m=0.0, still_s=0.0, goal=None, position_state=None)
    base.update(kw)
    return Snapshot(**base)


GOAL_DONE = Condition('goal', 'done')
STILL_1 = Condition('stand_still', 1.0)
ELAPSED_5 = Condition('elapsed', 5.0)


def test_group_needs_all_conditions():
    trig = ((GOAL_DONE, STILL_1),)
    assert not trigger_true(trig, snap(goal='succeeded', still_s=0.5))
    assert not trigger_true(trig, snap(goal=None, still_s=3.0))
    assert trigger_true(trig, snap(goal='succeeded', still_s=1.0))


def test_trigger_needs_any_group():
    trig = ((GOAL_DONE,), (ELAPSED_5,))
    assert not trigger_true(trig, snap(elapsed_s=4.9))
    assert trigger_true(trig, snap(elapsed_s=5.0))
    assert trigger_true(trig, snap(goal='aborted', elapsed_s=0.1))


def test_at_once():
    assert trigger_true(AT_ONCE, snap())


def test_stand_still():
    c = Condition('stand_still', 3.0)
    assert not condition_true(c, snap(still_s=2.99))
    assert condition_true(c, snap(still_s=3.0))


def test_traveled_distance():
    c = Condition('traveled_distance', 2.0)
    assert not condition_true(c, snap(traveled_m=1.999))
    assert condition_true(c, snap(traveled_m=2.0))


def test_elapsed():
    c = Condition('elapsed', 2.0)
    assert not condition_true(c, snap(elapsed_s=1.9))
    assert condition_true(c, snap(elapsed_s=2.1))


def test_goal_results():
    assert not condition_true(GOAL_DONE, snap(goal=None))
    for r in ('succeeded', 'aborted', 'canceled', 'rejected'):
        assert condition_true(GOAL_DONE, snap(goal=r))
    c = Condition('goal', 'canceled')
    assert condition_true(c, snap(goal='canceled'))
    assert not condition_true(c, snap(goal='aborted'))
    assert not condition_true(c, snap(goal=None))


def test_position_state():
    c = Condition('position_state', 'confirmed')
    assert condition_true(c, snap(position_state='confirmed'))
    assert not condition_true(c, snap(position_state='unconfirmed'))
    assert not condition_true(c, snap(position_state=None))


def test_event_fires_once():
    ev = EventState(Event('cut', ((Condition('traveled_distance', 2.0),),), Action('cancel_goal')))
    assert not ev.check(1.0, snap(traveled_m=1.0))
    assert ev.check(2.0, snap(traveled_m=2.0))
    assert ev.fired_t == 2.0
    assert not ev.check(3.0, snap(traveled_m=3.0))
    assert ev.fired_t == 2.0


def test_stand_still_clock_restarts_when_the_rover_moves():
    clock = StandStillClock(10.0)
    assert clock.update(10.5, 0.0) == 0.5
    assert clock.update(11.0, 0.005) == 1.0         # below 0.01 m/s: still standing
    assert clock.update(11.5, 0.2) == 0.0          # moving: the clock restarts
    assert clock.update(12.0, 0.0) == 0.5
    assert clock.update(13.5, 0.0) == 2.0


def test_stand_still_counts_from_the_act_start():
    # A rover that stood long before the act has stood 0 s when the act starts.
    clock = StandStillClock(50.0)
    assert clock.update(50.0, 0.0) == 0.0
    assert clock.update(51.0, 0.0) == 1.0
