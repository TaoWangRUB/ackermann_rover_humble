"""Wi-Fi mode (design D6): the gate, the command on the wire, and its ACK.

A change of network cuts the connection to the rover for a while, E-STOP and
Disarm included. So the gate refuses it while the rover is armed or while its
state is not known (stale telemetry), and lets nothing but the three modes
through.
"""
import asyncio
from pathlib import Path

import pytest
import yaml

from cc.ack_tracker import AckTracker
from cc.cmd_gateway import CommandGateway
from cc.event_bus import EventBus
from cc.safety_gate import SafetyGate
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import health_samples as samples

STALE_THRESHOLD_S = 15.0
ACCEPTED = (True, "Network mode preconditions met")
ARMED = (False, "Disarm before changing the Wi-Fi: the page loses its connection while the rover switches.")
STALE = (False, "Telemetry stale — cannot change the Wi-Fi")
CONFIG = Path(__file__).resolve().parents[1] / "config" / "control_center.yaml"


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


def gate(params: object, health: pb.RoverHealth | None, age_s: float = 0.0) -> tuple[bool, str]:
    """The gate's answer to set_network_mode with these params."""
    async def run() -> tuple[bool, str]:
        cache = await _cache_with(EventBus(), health, age_s)
        return await SafetyGate(cache, {}).check("set_network_mode", params)
    return asyncio.run(run())


# ── Gate ─────────────────────────────────────────────────────────────


@pytest.mark.parametrize("mode", ["auto", "rover", "home"])
def test_each_mode_is_accepted_while_disarmed(mode):
    assert gate({"mode": mode}, samples.network_home()) == ACCEPTED


@pytest.mark.parametrize("health", [samples.network_armed(), samples.legacy_armed(),
                                    samples.armed_in_manual()])
def test_armed_refuses(health):
    assert gate({"mode": "home"}, health) == ARMED


def test_stale_telemetry_refuses():
    assert gate({"mode": "rover"}, samples.network_home(), age_s=STALE_THRESHOLD_S + 1) == STALE
    # The last state said armed: still the stale answer, nothing is sent.
    assert gate({"mode": "rover"}, samples.network_armed(), age_s=STALE_THRESHOLD_S + 1) == STALE


def test_no_telemetry_at_all_refuses():
    assert gate({"mode": "auto"}, None) == STALE


@pytest.mark.parametrize("params, shown", [
    ({"mode": "ap"}, "'ap'"),
    ({"mode": "AUTO"}, "'AUTO'"),
    ({"mode": " rover"}, "' rover'"),
    ({"mode": ""}, "''"),
    ({"mode": None}, "None"),
    ({"mode": 1}, "1"),
    ({"mode": ["rover"]}, "['rover']"),
    ({}, "None"),
    (None, "None"),
    (["rover"], "None"),  # params that are not an object
])
def test_a_mode_outside_the_three_refuses(params, shown):
    assert gate(params, samples.network_home()) == (
        False, f"Network mode must be auto, rover or home, got {shown}")


def test_the_mode_is_checked_before_the_rover_state():
    assert gate({"mode": "ap"}, None)[1].startswith("Network mode must be")
    assert gate({"mode": "ap"}, samples.network_armed())[1].startswith("Network mode must be")


@pytest.mark.parametrize("health", [
    samples.check_battery_dark(),   # blockers for Arm
    samples.check_px4_link(),       # no flight controller: nothing can be armed
    samples.starting(),
    samples.legacy_ready(),         # older rover: it ignores the command, nothing breaks
])
def test_only_armed_and_stale_refuse(health):
    assert gate({"mode": "rover"}, health) == ACCEPTED


# ── Gateway: what goes on the wire ───────────────────────────────────


class FakeMqtt:
    def __init__(self) -> None:
        self.published: list[tuple[str, bytes, int]] = []

    def publish(self, topic: str, payload: bytes, qos: int = 0) -> None:
        self.published.append((topic, payload, qos))


def send(params: dict, health: pb.RoverHealth, cfg: dict | None = None) -> tuple[str | None, FakeMqtt]:
    """Send set_network_mode through the gateway. Return the refusal (or None) and what was published."""
    async def run() -> tuple[str | None, FakeMqtt]:
        bus = EventBus()
        cache = await _cache_with(bus, health, 0.0)
        mqtt = FakeMqtt()
        gateway = CommandGateway(bus, mqtt, SafetyGate(cache, {}), cfg or {})
        try:
            await gateway.send_command("set_network_mode", params)
        except ValueError as exc:
            return str(exc), mqtt
        return None, mqtt
    return asyncio.run(run())


def _command(payload: bytes) -> pb.RoverCommand:
    command = pb.RoverCommand()
    command.ParseFromString(payload)
    return command


@pytest.mark.parametrize("mode", ["auto", "rover", "home"])
def test_published_once_on_the_network_topic_with_qos_2(mode):
    refusal, mqtt = send({"mode": mode}, samples.network_home())
    assert refusal is None
    assert len(mqtt.published) == 1
    topic, payload, qos = mqtt.published[0]
    assert (topic, qos) == ("rover/cmd/network", 2)
    command = _command(payload)
    assert command.cmd_type == pb.CMD_SET_NETWORK_MODE == 13
    assert command.HasField("set_network_mode")
    assert command.set_network_mode.mode == mode
    assert command.cmd_id and command.issued_by == "dashboard" and command.timestamp > 0


def test_the_shipped_config_names_the_topic():
    cfg = yaml.safe_load(CONFIG.read_text())["cmd_gateway"]
    assert cfg["topics"]["network"] == "rover/cmd/network"
    _, mqtt = send({"mode": "rover"}, samples.network_home(), cfg)
    assert mqtt.published[0][0] == "rover/cmd/network"


def test_a_config_without_the_key_uses_the_same_topic():
    # The TX1's copy and the rover's generated copy were written before the key existed.
    cfg = yaml.safe_load(CONFIG.read_text())["cmd_gateway"]
    del cfg["topics"]["network"]
    _, mqtt = send({"mode": "rover"}, samples.network_home(), cfg)
    assert [(topic, qos) for topic, _, qos in mqtt.published] == [("rover/cmd/network", 2)]


def test_the_topic_can_be_configured():
    _, mqtt = send({"mode": "auto"}, samples.network_home(), {"topics": {"network": "test/net"}})
    assert mqtt.published[0][0] == "test/net"


def test_a_refused_change_publishes_nothing_and_carries_the_reason():
    refusal, mqtt = send({"mode": "rover"}, samples.network_armed())
    assert refusal == f"Safety gate rejected: {ARMED[1]}"
    assert mqtt.published == []

    refusal, mqtt = send({"mode": "ap"}, samples.network_home())
    assert refusal == "Safety gate rejected: Network mode must be auto, rover or home, got 'ap'"
    assert mqtt.published == []


# ── ACK: tracked like the other commands ─────────────────────────────


def test_the_rovers_accepted_ack_completes_the_command():
    # The rover acks ACCEPTED once it has handed the request on; it sends no
    # completion ACK because the page loses its connection during a switch.
    async def run() -> tuple[dict, dict]:
        bus = EventBus()
        cache = await _cache_with(bus, samples.network_home(), 0.0)
        tracker = AckTracker(bus, {})
        gateway = CommandGateway(bus, FakeMqtt(), SafetyGate(cache, {}), {})
        cmd_id = await gateway.send_command("set_network_mode", {"mode": "rover"})
        sent = dict(tracker.get_history()[0])
        ack = pb.CommandAck(cmd_id=cmd_id, cmd_type=pb.CMD_SET_NETWORK_MODE,
                            status=pb.ACK_ACCEPTED, message="Request handed to the network service")
        await bus.emit("evt.cmd_ack", data=ack)
        assert cmd_id not in tracker._pending
        return sent, tracker.get_history()[0]

    sent, answered = asyncio.run(run())
    assert (sent["cmd_type"], sent["ack_status"]) == ("set_network_mode", "SENT")
    assert answered["cmd_type"] == "set_network_mode"
    assert answered["ack_status"] == "ACK_ACCEPTED"
    assert answered["message"] == "Request handed to the network service"
