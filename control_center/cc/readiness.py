"""The rover's readiness verdict, as the Control Center applies it.

rover_monitor evaluates one verdict on the rover (RoverHealth.readiness): a
state, ready_to_arm and a list of reasons in plain words. This module holds
what the Control Center does with it: whether Arm may be sent, and the text of
a refusal. The page applies the same rules in ui/src/readiness.js.
"""
from typing import Any

# ReadinessItem.severity values (see proto/rover_health.proto).
BLOCKER = "blocker"
STARTING = "starting"


def get_readiness(health: Any) -> Any | None:
    """Return the verdict of a health message, or None when it carries none.

    Older rover software does not send the field. A verdict without a state
    says nothing either and is treated the same way.
    """
    if health is None or not health.HasField("readiness"):
        return None
    readiness = health.readiness
    return readiness if readiness.state else None


def blockers(readiness: Any) -> list[Any]:
    """Blockers in the order the operator should read them.

    A blocker the rover is fixing itself (healing) comes after the ones that
    need the operator; otherwise the rover's order is kept.
    """
    found = [item for item in readiness.items if item.severity == BLOCKER]
    return sorted(found, key=lambda item: item.healing)


def arm_allowed(readiness: Any) -> bool:
    """True when the verdict allows Arm from the Control Center.

    ready_to_arm is the rover's answer. A listed blocker refuses as well: by
    the contract the two never disagree, and if they do, not arming is the
    safe side.
    """
    return bool(readiness.ready_to_arm) and not blockers(readiness)


def describe_item(item: Any) -> str:
    """'<part>: <message> <action>' for one reason, without the empty pieces."""
    text = " ".join(piece for piece in (item.message.strip(), item.action.strip()) if piece)
    part = item.part.strip()
    if part and text:
        return f"{part}: {text}"
    return text or part or item.code or "The rover gave no reason."


def starting_parts(readiness: Any) -> list[str]:
    """Names of the parts that have not come up yet, each once."""
    parts: list[str] = []
    for item in readiness.items:
        part = item.part.strip()
        if item.severity == STARTING and part and part not in parts:
            parts.append(part)
    return parts


def arm_refusal(readiness: Any) -> str:
    """Why Arm is refused, in the rover's own words."""
    if readiness.state == "ARMED":
        return "The rover is already armed."

    found = blockers(readiness)
    if found:
        return describe_item(found[0])

    if readiness.state == "STARTING":
        parts = starting_parts(readiness)
        waiting_for = f" ({', '.join(parts)})" if parts else ""
        return f"The rover is still starting up{waiting_for}. Wait until it reports ready."
    if readiness.state == "RECOVERING":
        return "The rover is fixing a problem by itself. Wait until it reports ready."
    return f"The rover reports it is not ready to arm (state {readiness.state})."
