"""Arm gate: the rover's readiness verdict decides, and a refusal gives its reason."""
import asyncio

import pytest

from cc.cmd_gateway import CommandGateway
from cc.event_bus import EventBus
from cc.safety_gate import SafetyGate
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import health_samples as samples

STALE_THRESHOLD_S = 15.0


async def _cache_with(bus: EventBus, health: pb.RoverHealth | None, age_s: float) -> TelemetryCache:
    """A telemetry cache that received `health` `age_s` seconds ago."""
    cache = TelemetryCache(bus, {"stale_threshold_s": STALE_THRESHOLD_S})
    if health is not None:
        # Same events, in the same order, as mqtt_receiver emits per message.
        await bus.emit("evt.health", data=health)
        await bus.emit("evt.health.px4", data=health.px4)
        for key in cache._updated_at:
            cache._updated_at[key] -= age_s
    return cache


def gate(cmd_type: str, health: pb.RoverHealth | None, age_s: float = 0.0) -> tuple[bool, str]:
    """The gate's answer to one command."""
    async def run() -> tuple[bool, str]:
        cache = await _cache_with(EventBus(), health, age_s)
        return await SafetyGate(cache, {}).check(cmd_type)
    return asyncio.run(run())


# ── Rover with a readiness verdict ───────────────────────────────────


def test_ready_rover_can_be_armed():
    assert gate("arm", samples.ready()) == (True, "Arm preconditions met")


def test_warnings_do_not_block():
    assert gate("arm", samples.ready_with_warning())[0] is True


def test_bench_mode_arms_with_battery_and_darkness_as_warnings():
    assert gate("arm", samples.ready_bench())[0] is True


def test_check_refuses_with_part_message_and_action_of_the_first_blocker():
    assert gate("arm", samples.check_battery_dark()) == (
        False, "Battery: The drive battery is empty or not connected. Connect a charged battery.")


def test_blocker_without_an_action_gives_part_and_message():
    assert gate("arm", samples.check_px4_preflight()) == (
        False, "Flight controller: The flight controller's own safety checks do not pass.")


def test_drive_mode_blocker_refuses():
    assert gate("arm", samples.drive_mode_rc()) == (
        False,
        "Drive mode: The rover is on hold and leaves the choice of mode to the remote control. "
        "Put the mode switch of the remote control in the middle position. "
        "If it is already there, move it away and back.",
    )


def test_recovering_refuses_with_what_the_rover_is_doing():
    assert gate("arm", samples.recovering()) == (
        False,
        "Depth camera: The rover is restarting the depth camera. "
        "No action is needed. Wait until it is ready.",
    )


def test_recovering_without_an_item_gives_a_sentence():
    health = samples.recovering()
    del health.readiness.items[:]
    assert gate("arm", health) == (
        False, "The rover is fixing a problem by itself. Wait until it reports ready.")


def test_blocker_that_needs_the_operator_comes_before_one_being_fixed():
    # The part being restarted is first in the list; the battery is what the
    # operator can do something about.
    health = samples.check_with_recovery()
    assert [item.code for item in health.readiness.items][0] == "RECOVERING_DEPTH_CAMERA"
    assert gate("arm", health)[1].startswith("Battery: ")


def test_starting_refuses_and_names_the_parts_still_starting():
    assert gate("arm", samples.starting()) == (
        False,
        "The rover is still starting up (Drive mode, Flight controller, Depth camera, Map, "
        "Navigation). Wait until it reports ready.",
    )


def test_starting_without_an_item_gives_a_sentence():
    health = samples.starting()
    del health.readiness.items[:]
    assert gate("arm", health) == (
        False, "The rover is still starting up. Wait until it reports ready.")


def test_armed_rover_is_not_armed_again():
    assert gate("arm", samples.armed_with_warning()) == (False, "The rover is already armed.")


def test_verdict_decides_even_when_px4_checks_pass():
    # PX4 knows nothing about the drive battery or the light: its own checks
    # pass, and the rover still refuses.
    health = samples.check_battery_dark()
    assert health.px4.armable is True
    assert gate("arm", health)[0] is False


def test_listed_blocker_refuses_even_if_ready_to_arm_is_set():
    health = samples.check_battery_dark()
    health.readiness.state = "READY"
    health.readiness.ready_to_arm = True
    allowed, reason = gate("arm", health)
    assert allowed is False
    assert reason.startswith("Battery: ")


def test_not_ready_without_any_reason_still_refuses():
    health = samples.ready()
    health.readiness.ready_to_arm = False
    assert gate("arm", health) == (
        False, "The rover reports it is not ready to arm (state READY).")


@pytest.mark.parametrize("state", ["STARTING", "CHECK", "RECOVERING", "ARMED", "SOMETHING_NEW"])
def test_every_state_but_ready_refuses(state):
    health = samples.ready()
    health.readiness.state = state
    health.readiness.ready_to_arm = False
    allowed, reason = gate("arm", health)
    assert allowed is False
    assert reason


# ── Checked before the verdict ───────────────────────────────────────


def test_stale_telemetry_refuses_even_when_the_last_verdict_was_ready():
    assert gate("arm", samples.ready(), age_s=STALE_THRESHOLD_S + 1) == (
        False, "Telemetry stale — cannot arm")


def test_no_telemetry_at_all_refuses():
    assert gate("arm", None) == (False, "Telemetry stale — cannot arm")


def test_px4_not_connected_refuses_before_the_verdict_is_read():
    health = samples.ready()
    health.px4.connected = False
    assert gate("arm", health) == (False, "PX4 not connected — cannot arm")


# ── Rover without a readiness verdict (older software) ───────────────


def test_legacy_rover_arms_when_px4_checks_pass():
    health = samples.legacy_ready()
    assert not health.HasField("readiness")
    assert gate("arm", health) == (True, "Arm preconditions met")


def test_legacy_rover_refuses_when_px4_checks_fail():
    assert gate("arm", samples.legacy_checks_failing()) == (
        False, "PX4 preflight checks failed — cannot arm")


def test_legacy_rover_stale_and_disconnected():
    assert gate("arm", samples.legacy_ready(), age_s=STALE_THRESHOLD_S + 1) == (
        False, "Telemetry stale — cannot arm")
    health = samples.legacy_ready()
    health.px4.connected = False
    assert gate("arm", health) == (False, "PX4 not connected — cannot arm")


def test_verdict_without_a_state_counts_as_no_verdict():
    health = samples.empty_readiness()
    assert health.HasField("readiness")
    assert gate("arm", health) == (True, "Arm preconditions met")
    health.px4.armable = False
    assert gate("arm", health) == (False, "PX4 preflight checks failed — cannot arm")


# ── Stopping the rover is never refused ──────────────────────────────


@pytest.mark.parametrize("cmd_type", ["disarm", "estop"])
@pytest.mark.parametrize("health, age_s", [
    (None, 0.0),
    (samples.check_battery_dark(), 0.0),
    (samples.starting(), 0.0),
    (samples.check_px4_link(), 0.0),
    (samples.armed_with_warning(), STALE_THRESHOLD_S + 1),
])
def test_disarm_and_estop_are_always_allowed(cmd_type, health, age_s):
    assert gate(cmd_type, health, age_s)[0] is True


# ── The other commands keep their own checks ─────────────────────────


def test_other_commands_do_not_depend_on_the_verdict():
    blocked = samples.check_battery_dark()
    assert gate("set_mode", blocked)[0] is True
    assert gate("set_ekf_origin", blocked)[0] is True
    assert gate("drive", blocked) == (False, "Not armed — cannot drive")
    assert gate("nav_goal", blocked) == (False, "Not armed — cannot navigate")

    armed = samples.armed_with_warning()
    assert gate("drive", armed)[0] is True
    assert gate("nav_goal", armed)[0] is True
    assert gate("set_ekf_origin", armed) == (False, "Armed — disarm before changing the EKF origin")

    assert gate("set_mode", samples.ready(), age_s=STALE_THRESHOLD_S + 1)[0] is False
    assert gate("drive", armed, age_s=STALE_THRESHOLD_S + 1)[0] is False
    assert gate("set_mode", samples.check_px4_link()) == (
        False, "PX4 not connected — cannot change mode")


# ── Through the gateway: a refused Arm is not published ──────────────


class FakeMqtt:
    def __init__(self) -> None:
        self.published: list[tuple[str, bytes, int]] = []

    def publish(self, topic: str, payload: bytes, qos: int = 0) -> None:
        self.published.append((topic, payload, qos))


def send(cmd_type: str, health: pb.RoverHealth, params: dict | None = None) -> tuple[str | None, FakeMqtt]:
    """Send a command through the gateway. Return the refusal (or None) and what was published."""
    async def run() -> tuple[str | None, FakeMqtt]:
        bus = EventBus()
        cache = await _cache_with(bus, health, 0.0)
        mqtt = FakeMqtt()
        gateway = CommandGateway(bus, mqtt, SafetyGate(cache, {}), {})
        try:
            await gateway.send_command(cmd_type, params or {})
        except ValueError as exc:
            return str(exc), mqtt
        return None, mqtt
    return asyncio.run(run())


def test_refused_arm_publishes_nothing_and_carries_the_rovers_reason():
    refusal, mqtt = send("arm", samples.check_battery_dark())
    assert refusal == (
        "Safety gate rejected: Battery: The drive battery is empty or not connected. "
        "Connect a charged battery.")
    assert mqtt.published == []


def test_accepted_arm_is_published_once_on_the_arm_topic():
    refusal, mqtt = send("arm", samples.ready())
    assert refusal is None
    assert len(mqtt.published) == 1
    topic, payload, qos = mqtt.published[0]
    assert (topic, qos) == ("rover/cmd/arm", 2)
    command = pb.RoverCommand()
    command.ParseFromString(payload)
    assert command.cmd_type == pb.CMD_ARM


def test_disarm_is_published_while_arming_is_refused():
    refusal, mqtt = send("disarm", samples.check_battery_dark())
    assert refusal is None
    assert [topic for topic, _, _ in mqtt.published] == ["rover/cmd/disarm"]


# ── A Nav2 goal carries its frame ────────────────────────────────────


def _published_goal(mqtt: FakeMqtt) -> pb.NavGoal:
    assert len(mqtt.published) == 1
    topic, payload, _qos = mqtt.published[0]
    assert topic == "rover/cmd/goal"
    command = pb.RoverCommand()
    command.ParseFromString(payload)
    assert command.cmd_type == pb.CMD_NAV_GOAL
    return command.nav_goal


def test_goal_from_the_ego_view_keeps_its_frame_and_pose():
    # The ego view's goal tool places goals in odom when SLAM has no map pose.
    refusal, mqtt = send("nav_goal", samples.armed_with_warning(), {
        "latitude": 2.5, "longitude": -0.75, "altitude": 0.0, "yaw_deg": 90.0, "frame_id": "odom"})
    assert refusal is None
    goal = _published_goal(mqtt)
    assert (goal.latitude, goal.longitude, goal.yaw_deg) == (2.5, -0.75, 90.0)
    assert goal.frame_id == "odom"


def test_goal_without_a_frame_leaves_it_empty_so_the_rover_uses_map():
    refusal, mqtt = send("nav_goal", samples.armed_with_warning(), {"latitude": 1.0, "longitude": 2.0})
    assert refusal is None
    assert _published_goal(mqtt).frame_id == ""
