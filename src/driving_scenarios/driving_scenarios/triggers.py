"""Conditions and triggers on a state snapshot (pure, no ROS).

As in OpenSCENARIO: a trigger is true when at least one of its condition groups is
true, a group is true when all of its conditions are true, and a condition is true
while its expression holds. An event fires once, the first time its start trigger is
true.

Every condition is taken within its act: elapsed time and travelled distance count
from the act's start, and the stand-still clock starts at the act's start at the
latest, so standing before the act does not count.
"""

from dataclasses import dataclass
from typing import Optional

from .scenario import Condition, Event, Trigger

# Below this true speed of base_link the rover stands (StandStillCondition).
STAND_STILL_SPEED_MPS = 0.01


@dataclass
class Snapshot:
    elapsed_s: float                   # sim seconds since the act started
    traveled_m: float                  # path of base_link since the act started
    still_s: float                     # sim seconds the rover has stood, within the act
    goal: Optional[str] = None         # the act's goal result: None while it runs or without
                                       # a goal; succeeded / aborted / canceled / rejected
    position_state: Optional[str] = None   # the localizer's state (None: no status yet)


def condition_true(c: Condition, s: Snapshot) -> bool:
    if c.kind == 'stand_still':
        return s.still_s >= c.value
    if c.kind == 'traveled_distance':
        return s.traveled_m >= c.value
    if c.kind == 'elapsed':
        return s.elapsed_s >= c.value
    if c.kind == 'goal':
        if s.goal is None:
            return False
        return c.value == 'done' or c.value == s.goal
    if c.kind == 'position_state':
        return s.position_state == c.value
    raise ValueError(f'unknown condition {c.kind}')


def trigger_true(trigger: Trigger, s: Snapshot) -> bool:
    """Any group whose conditions all hold (an empty group holds at once)."""
    return any(all(condition_true(c, s) for c in group) for group in trigger)


class StandStillClock:
    """Seconds the rover has stood: restarts whenever the true speed reaches
    STAND_STILL_SPEED_MPS; starts at the act's start."""

    def __init__(self, t0: float):
        self.since = t0

    def update(self, t: float, speed: float) -> float:
        if speed >= STAND_STILL_SPEED_MPS:
            self.since = t
        return max(0.0, t - self.since)


class EventState:
    """An event of the running act: fires once, the first time its start trigger holds."""

    def __init__(self, event: Event):
        self.event = event
        self.fired_t: Optional[float] = None

    @property
    def fired(self) -> bool:
        return self.fired_t is not None

    def check(self, t: float, s: Snapshot) -> bool:
        """True exactly once: when the trigger holds for the first time."""
        if self.fired_t is not None:
            return False
        if trigger_true(self.event.start_trigger, s):
            self.fired_t = t
            return True
        return False
