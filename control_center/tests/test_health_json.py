"""The JSON the page receives for a health message.

The page reads camelCase keys, and proto3 JSON leaves out every field that
holds its default (false, 0, "", an empty list). The page's logic in
ui/src/readiness.js depends on both.
"""
import asyncio
import json
from pathlib import Path

from cc.dashboard_server import DashboardServer
from cc.event_bus import EventBus
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import health_samples as samples

FIXTURE = Path(__file__).parent / "fixtures" / "health_samples.json"


class FakeWebSocket:
    def __init__(self) -> None:
        self.sent: list[str] = []

    async def send_text(self, text: str) -> None:
        self.sent.append(text)


def page_json(*messages: pb.RoverHealth) -> dict:
    """What a page on /ws/health holds after the rover sent these messages."""
    async def run() -> dict:
        bus = EventBus()
        cache = TelemetryCache(bus, {})
        dashboard = DashboardServer(bus, cache, gateway=None, ack_tracker=None, cfg={})
        page = FakeWebSocket()
        dashboard._health_ws_clients.add(page)
        for health in messages:
            # Same events, in the same order, as mqtt_receiver emits per message.
            await bus.emit("evt.health", data=health)
            await bus.emit("evt.health.px4", data=health.px4)
        assert len(page.sent) == len(messages)
        return json.loads(page.sent[-1])
    return asyncio.run(run())


def test_blockers_arrive_with_part_message_and_action():
    readiness = page_json(samples.check_battery_dark())["readiness"]
    assert readiness["state"] == "CHECK"
    assert "readyToArm" not in readiness  # false is left out
    assert readiness["items"] == [
        {
            "code": "BATTERY",
            "severity": "blocker",
            "part": "Battery",
            "message": "The drive battery is empty or not connected.",
            "action": "Connect a charged battery.",
        },
        {
            "code": "TOO_DARK",
            "severity": "blocker",
            "part": "Lighting",
            "message": "It is too dark for the cameras.",
            "action": "Switch on a light or move the rover into the light.",
        },
    ]


def test_ready_carries_ready_to_arm_and_no_items():
    readiness = page_json(samples.ready())["readiness"]
    assert readiness == {
        "state": "READY",
        "readyToArm": True,
        "driveMode": "RoverManual",
        "driveModeState": "active",
        "supervisorState": "watching",
    }


def test_healing_is_only_present_when_true():
    items = page_json(samples.recovering())["readiness"]["items"]
    assert items[0] == {
        "code": "RECOVERING_DEPTH_CAMERA",
        "severity": "blocker",
        "part": "Depth camera",
        "message": "The rover is restarting the depth camera.",
        "action": "No action is needed. Wait until it is ready.",
        "healing": True,
    }
    assert "healing" not in items[1]


def test_an_empty_action_is_left_out():
    (item,) = page_json(samples.check_px4_preflight())["readiness"]["items"]
    assert "action" not in item


def test_drive_mode_and_bench_mode_keys():
    selecting = page_json(samples.drive_mode_selecting())["readiness"]
    assert selecting["driveMode"] == "RoverManual"
    assert selecting["driveModeState"] == "selecting"
    assert selecting["driveModeDetail"] == "attempt 2"
    assert "benchMode" not in selecting

    not_reported = page_json(samples.drive_mode_not_reported())["readiness"]
    assert "driveMode" not in not_reported
    assert "driveModeState" not in not_reported

    assert page_json(samples.ready_bench())["readiness"]["benchMode"] is True


def test_remote_control_is_only_present_when_connected():
    assert page_json(samples.drive_mode_rc())["px4"]["rcConnected"] is True
    assert "rcConnected" not in page_json(samples.ready())["px4"]


def test_brightness_per_camera():
    cameras = {cam["cameraId"]: cam for cam in page_json(samples.check_battery_dark())["cameras"]}
    assert cameras["d435i"]["brightness"] == 0.25
    assert cameras["t265"]["brightness"] == -1.0  # not measured

    # A completely black image is 0, which proto3 JSON leaves out.
    black = samples.check_battery_dark()
    black.cameras[0].brightness = 0.0
    assert "brightness" not in page_json(black)["cameras"][0]


def test_older_rover_software_sends_none_of_it():
    health = page_json(samples.legacy_ready())
    assert "readiness" not in health
    assert "rcConnected" not in health["px4"]
    assert all("brightness" not in cam for cam in health["cameras"])
    assert "network" not in health


def test_a_verdict_without_content_arrives_as_an_empty_object():
    assert page_json(samples.empty_readiness())["readiness"] == {}


# ── Rover network (design D6) ────────────────────────────────────────


def test_network_arrives_with_camel_case_keys():
    assert page_json(samples.network_rover())["network"] == {
        "mode": "rover",
        "active": "rover",
        "ssid": "rover",
        "address": "10.43.0.1",
        "clients": 1,
        "detail": "The rover offers its own network.",
        "lastResult": "ok",
    }
    switching = page_json(samples.network_switching())["network"]
    assert switching["revertInS"] == 85
    assert page_json(samples.network_reverted())["network"]["lastResult"] == "reverted"


def test_network_fields_that_are_empty_or_zero_are_left_out():
    # No device joined (0), no countdown (0), no detail and no last result ("").
    assert page_json(samples.network_home())["network"] == {
        "mode": "auto", "active": "home", "ssid": "HomeNet", "address": "192.168.0.42",
    }
    assert page_json(samples.network_switching())["network"] == {
        "mode": "home", "active": "switching", "detail": "Joining the home Wi-Fi.", "revertInS": 85,
    }


def test_a_rover_without_the_network_service_sends_no_network():
    # The rover leaves the field out while its network state is missing or stale.
    assert "network" not in page_json(samples.ready())


def test_a_network_state_without_content_arrives_as_an_empty_object():
    assert page_json(samples.network_empty())["network"] == {}


def test_px4_state_and_verdict_come_from_the_same_message():
    # The page compares the two (is the rover armed, is a drive mode active).
    # At the moment of arming they must not be one message apart.
    health = page_json(samples.ready(), samples.armed_with_warning())
    assert health["readiness"]["state"] == "ARMED"
    assert health["px4"]["armed"] is True


def test_fixture_for_the_page_tests_is_up_to_date():
    # ui/test/readiness.test.js reads this file. If this fails, a sample or
    # the proto changed: write the file again (see tests/health_samples.py).
    assert FIXTURE.read_text() == samples.dumps()


def test_fixture_holds_what_the_page_receives():
    stored = json.loads(FIXTURE.read_text())
    assert list(stored) == sorted(samples.SAMPLES)
    for name, build in samples.SAMPLES.items():
        assert stored[name]["health"] == page_json(build()), name
