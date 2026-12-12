"""Health messages a rover can send, for the Control Center tests.

Each sample is a RoverHealth as rover_monitor publishes it. The texts of the
readiness items follow rover_monitor (src/rover_monitor/src/readiness.cpp),
but they are examples: the Control Center shows whatever text the rover sends
and depends only on the fields.

The network samples (design D6) follow the state file of rover-network.service
in the same way: the detail texts are examples.

The same samples, as the JSON the page receives together with the gate's
answers to Arm and to a change of the Wi-Fi mode, are stored in
fixtures/health_samples.json and read by the page's tests
(ui/test/readiness.test.js, ui/test/network.test.js), so the backend and the
page are tested against one set of messages. After changing a sample, the gate
or the proto, write the file again (from control_center/):

    python -m tests.health_samples > tests/fixtures/health_samples.json
"""
import asyncio
import json
from typing import Callable

from google.protobuf.json_format import MessageToDict

from cc.event_bus import EventBus
from cc.safety_gate import SafetyGate
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb

# nav_state values of PX4 with the labels rover_monitor gives them.
NAV_MANUAL = (0, "MANUAL")
NAV_HOLD = (4, "AUTO_LOITER")
NAV_DRIVE_MODE = (23, "EXTERNAL1")

IF_THIS_STAYS = "If this stays, switch the rover off, wait 10 seconds and switch it on again."
NO_ACTION_STARTING = "No action is needed. Starting takes a few minutes after power-on."
MODE_SWITCH = ("Put the mode switch of the remote control in the middle position. "
               "If it is already there, move it away and back.")


def _base(nav: tuple[int, str] = NAV_DRIVE_MODE) -> pb.RoverHealth:
    """A healthy, disarmed rover as older rover software reports it."""
    health = pb.RoverHealth(seq=7, timestamp=1795000000000, overall_health="OK",
                            slam_latency_ms=40.0)
    px4 = health.px4
    px4.connected = True
    px4.armable = True
    px4.nav_state, px4.nav_state_label = nav
    px4.battery_voltage_v = 11.5
    px4.battery_current_a = 0.5
    px4.battery_remaining_pct = 80.0
    px4.heartbeat_age_ms = 120
    px4.ekf_origin_set = True
    px4.ekf_origin_lat_deg = 51.4934
    px4.ekf_origin_lon_deg = 7.412
    px4.ekf_origin_alt_m = 100.0

    depth = health.cameras.add()
    depth.camera_id = "d435i"
    depth.connected = True
    depth.stream_available = True
    depth.stream_fps = 30.0
    depth.depth_fps = 30.0
    depth.depth_quality_sampled = 0.75
    depth.frame_delta_ms = 33.0
    depth.imu_active = True

    tracking = health.cameras.add()
    tracking.camera_id = "t265"
    tracking.connected = True
    tracking.odom_active = True
    tracking.imu_active = True

    jetson = health.jetson
    jetson.cpu_usage_pct.extend([25.0, 30.0, 20.0, 35.0, 40.0, 22.0])
    jetson.gpu_usage_pct = 10.0
    jetson.ram_used_mb = 4200
    jetson.ram_total_mb = 7772
    jetson.disk_free_gb = 80.5
    jetson.temp_cpu_c = 45.5
    jetson.uptime_s = 900

    health.nav2.available = True
    health.nav2.goal_status_label = "IDLE"
    return health


def _with_readiness(state: str, nav: tuple[int, str] = NAV_DRIVE_MODE,
                    drive_mode_state: str = "active") -> pb.RoverHealth:
    """A rover with the readiness verdict: brightness, remote control, drive mode."""
    health = _base(nav)
    health.cameras[0].brightness = 26.0  # a room with the light on
    health.cameras[1].brightness = -1.0  # not measured on the tracking camera
    readiness = health.readiness
    readiness.state = state
    readiness.ready_to_arm = state == "READY"
    readiness.drive_mode = "RoverManual"
    readiness.drive_mode_state = drive_mode_state
    readiness.supervisor_state = "watching"
    return health


def _item(health: pb.RoverHealth, code: str, severity: str, part: str, message: str,
          action: str = "", healing: bool = False) -> None:
    health.readiness.items.add(code=code, severity=severity, part=part, message=message,
                               action=action, healing=healing)


def _no_battery(health: pb.RoverHealth, severity: str = "blocker") -> None:
    health.px4.battery_voltage_v = 0.25  # a flight controller powered over USB
    health.px4.battery_remaining_pct = 0.0
    _item(health, "BATTERY", severity, "Battery",
          "The drive battery is empty or not connected.", "Connect a charged battery.")


def _too_dark(health: pb.RoverHealth, severity: str = "blocker") -> None:
    health.cameras[0].brightness = 0.25
    _item(health, "TOO_DARK", severity, "Lighting",
          "It is too dark for the cameras.", "Switch on a light or move the rover into the light.")


def _depth_camera_down(health: pb.RoverHealth) -> None:
    depth = health.cameras[0]
    depth.connected = False
    depth.stream_available = False
    depth.stream_fps = 0.0
    depth.depth_fps = 0.0
    depth.brightness = -1.0


def _no_navigation(health: pb.RoverHealth) -> None:
    health.nav2.available = False
    _item(health, "NAVIGATION", "warning", "Navigation",
          "The rover cannot drive to a goal by itself.", f"Wait a few minutes. {IF_THIS_STAYS}")


# ── Rover without a readiness verdict (older software) ───────────────


def legacy_ready() -> pb.RoverHealth:
    return _base()


def legacy_hold() -> pb.RoverHealth:
    return _base(NAV_HOLD)


def legacy_checks_failing() -> pb.RoverHealth:
    health = _base()
    health.px4.armable = False
    return health


def legacy_armed() -> pb.RoverHealth:
    health = _base()
    health.px4.armed = True
    return health


def empty_readiness() -> pb.RoverHealth:
    """The readiness field is there, but nothing is in it: no verdict."""
    health = _base()
    health.readiness.SetInParent()
    return health


# ── Rover with a readiness verdict ───────────────────────────────────


def starting() -> pb.RoverHealth:
    """A few seconds after power-on: nothing to do but wait."""
    health = _with_readiness("STARTING", NAV_HOLD, "selecting")
    health.px4.armable = False
    health.readiness.drive_mode_detail = "attempt 1"
    _depth_camera_down(health)
    health.nav2.available = False
    for code, part, message in (
        ("DRIVE_MODE", "Drive mode", "The drive mode is not selected yet."),
        ("PX4_PREFLIGHT", "Flight controller", "The flight controller is still running its start checks."),
        ("DEPTH_CAMERA", "Depth camera", "The depth camera is still starting."),
        ("MAP", "Map", "The map is still starting."),
        ("NAVIGATION", "Navigation", "Navigation is still starting."),
    ):
        _item(health, code, "starting", part, message, NO_ACTION_STARTING)
    return health


def ready() -> pb.RoverHealth:
    return _with_readiness("READY")


def ready_with_warning() -> pb.RoverHealth:
    health = _with_readiness("READY")
    _no_navigation(health)
    return health


def ready_still_starting() -> pb.RoverHealth:
    """Ready to arm while a part that does not block is still coming up."""
    health = _with_readiness("READY")
    health.nav2.available = False
    _item(health, "NAVIGATION", "starting", "Navigation", "Navigation is still starting.",
          NO_ACTION_STARTING)
    return health


def ready_bench() -> pb.RoverHealth:
    """Bench mode: no drive battery and a dark room only warn."""
    health = _with_readiness("READY")
    health.readiness.bench_mode = True
    _no_battery(health, "warning")
    _too_dark(health, "warning")
    return health


def check_battery_dark() -> pb.RoverHealth:
    health = _with_readiness("CHECK")
    _no_battery(health)
    _too_dark(health)
    return health


def check_px4_link() -> pb.RoverHealth:
    health = _with_readiness("CHECK", NAV_HOLD, "waiting")
    health.px4.connected = False
    health.px4.armable = False
    _item(health, "PX4_LINK", "blocker", "Flight controller",
          "The rover's computer gets no status from the flight controller.",
          "Check the cables between the flight controller and the rover's computer. "
          + IF_THIS_STAYS)
    return health


def check_px4_preflight() -> pb.RoverHealth:
    """A blocker without an action."""
    health = _with_readiness("CHECK")
    health.px4.armable = False
    _item(health, "PX4_PREFLIGHT", "blocker", "Flight controller",
          "The flight controller's own safety checks do not pass.")
    return health


def recovering() -> pb.RoverHealth:
    """The rover restarts its depth camera; the map and navigation wait for it."""
    health = _with_readiness("RECOVERING")
    health.readiness.supervisor_state = "acting"
    _depth_camera_down(health)
    health.nav2.available = False
    _item(health, "RECOVERING_DEPTH_CAMERA", "blocker", "Depth camera",
          "The rover is restarting the depth camera.",
          "No action is needed. Wait until it is ready.", healing=True)
    _item(health, "MAP", "warning", "Map", "The rover has no position on its map.",
          "The map needs both cameras. It starts by itself when they work.")
    _item(health, "NAVIGATION", "warning", "Navigation",
          "The rover cannot drive to a goal by itself.",
          "Navigation needs the map. It starts by itself when the map works.")
    return health


def check_with_recovery() -> pb.RoverHealth:
    """A part is being restarted and the battery needs the operator.

    The rover lists the battery first; here the order is the other way round,
    to show that the Control Center does not depend on it.
    """
    health = recovering()
    health.readiness.state = "CHECK"
    _no_battery(health)
    return health


def armed_with_warning() -> pb.RoverHealth:
    health = _with_readiness("ARMED")
    health.px4.armed = True
    health.px4.rc_connected = True
    _no_navigation(health)
    return health


def drive_mode_selecting() -> pb.RoverHealth:
    """Back in Hold after startup: the rover selects its drive mode again."""
    health = _with_readiness("RECOVERING", NAV_HOLD, "selecting")
    health.readiness.drive_mode_detail = "attempt 2"
    _item(health, "DRIVE_MODE", "blocker", "Drive mode", "The rover is selecting its drive mode.",
          "No action is needed. This takes a few seconds.", healing=True)
    return health


def drive_mode_rc() -> pb.RoverHealth:
    """A remote control is on: its mode switch chooses, the rover stays in Hold."""
    health = _with_readiness("CHECK", NAV_HOLD, "rc")
    health.px4.rc_connected = True
    _item(health, "DRIVE_MODE", "blocker", "Drive mode",
          "The rover is on hold and leaves the choice of mode to the remote control.", MODE_SWITCH)
    return health


def drive_mode_operator() -> pb.RoverHealth:
    """Mode switch down: PX4 Manual, driven with the sticks."""
    health = _with_readiness("CHECK", NAV_MANUAL, "operator")
    health.px4.rc_connected = True
    _item(health, "DRIVE_MODE", "blocker", "Drive mode",
          "The flight controller is set to driving with the remote control sticks.",
          "Put the mode switch of the remote control in the middle position.")
    return health


def drive_mode_failed() -> pb.RoverHealth:
    health = _with_readiness("CHECK", NAV_HOLD, "failed")
    # As the drive program writes it (px4_bringup drive_mode_selector.hpp).
    health.readiness.drive_mode_detail = (
        "attempt 11, no effect, retrying every 10 s, PX4 answered: denied")
    _item(health, "DRIVE_MODE", "blocker", "Drive mode", "The rover could not select its drive mode.",
          f"Press Activate in the Control Center. {IF_THIS_STAYS}")
    return health


def drive_mode_off() -> pb.RoverHealth:
    health = _with_readiness("CHECK", NAV_HOLD, "off")
    _item(health, "DRIVE_MODE", "blocker", "Drive mode",
          "This rover does not select its drive mode by itself.",
          "Press Activate in the Control Center.")
    return health


def drive_mode_not_reported() -> pb.RoverHealth:
    """The verdict is there, but the drive program reports nothing."""
    health = _with_readiness("CHECK", NAV_HOLD, "")
    health.readiness.drive_mode = ""
    _item(health, "DRIVE_MODE", "blocker", "Drive mode", "The rover is not in its drive mode.",
          f"Press Activate in the Control Center. {IF_THIS_STAYS}")
    return health


def armed_in_manual() -> pb.RoverHealth:
    """Armed with the remote control, in a mode this page cannot drive."""
    health = _with_readiness("ARMED", NAV_MANUAL, "armed")
    health.px4.armed = True
    health.px4.rc_connected = True
    _item(health, "DRIVE_MODE", "blocker", "Drive mode",
          "The rover is armed, but not in its drive mode.",
          "Disarm before driving from the Control Center.")
    return health


# ── Rover network (design D6) ────────────────────────────────────────
# The rover without these (every sample above) reports no network: older
# software, or no network service on the rover.

HOME_SSID = "HomeNet"
HOME_ADDRESS = "192.168.0.42"
ROVER_SSID = "rover"
ROVER_ADDRESS = "10.43.0.1"


def _network(health: pb.RoverHealth, mode: str, active: str, ssid: str = "", address: str = "",
             clients: int = 0, detail: str = "", revert_in_s: int = 0,
             last_result: str = "") -> pb.RoverHealth:
    network = health.network
    network.mode = mode
    network.active = active
    network.ssid = ssid
    network.address = address
    network.clients = clients
    network.detail = detail
    network.revert_in_s = revert_in_s
    network.last_result = last_result
    return health


def network_home() -> pb.RoverHealth:
    """Automatic, on the home Wi-Fi: nothing to report beyond the network itself."""
    return _network(ready(), "auto", "home", HOME_SSID, HOME_ADDRESS)


def network_rover() -> pb.RoverHealth:
    """The operator chose the rover's own network, and one device joined it."""
    return _network(ready(), "rover", "rover", ROVER_SSID, ROVER_ADDRESS, clients=1,
                    detail="The rover offers its own network.", last_result="ok")


def network_waiting_for_device() -> pb.RoverHealth:
    """Just changed to the rover's own network: it goes back unless a device joins."""
    return _network(ready(), "rover", "rover", ROVER_SSID, ROVER_ADDRESS, revert_in_s=170,
                    detail="Waiting for a device to join.")


def network_switching() -> pb.RoverHealth:
    """Leaving the rover's own network for the home Wi-Fi."""
    return _network(ready(), "home", "switching", detail="Joining the home Wi-Fi.", revert_in_s=85)


def network_reverted() -> pb.RoverHealth:
    """No device joined the rover's own network in time: back on the home Wi-Fi."""
    return _network(ready(), "auto", "home", HOME_SSID, HOME_ADDRESS, last_result="reverted",
                    detail="No device joined the rover network within 3 minutes. "
                           "Back on the home Wi-Fi.")


def network_none() -> pb.RoverHealth:
    """Home Wi-Fi only, and the home Wi-Fi is out of range."""
    return _network(ready(), "home", "none", detail="The home Wi-Fi is not in range.",
                    last_result="ok")


def network_armed() -> pb.RoverHealth:
    return _network(armed_with_warning(), "auto", "home", HOME_SSID, HOME_ADDRESS)


def network_empty() -> pb.RoverHealth:
    """The network field is there, but nothing is in it: no network state."""
    health = ready()
    health.network.SetInParent()
    return health


SAMPLES: dict[str, Callable[[], pb.RoverHealth]] = {
    sample.__name__: sample for sample in (
        legacy_ready, legacy_hold, legacy_checks_failing, legacy_armed, empty_readiness,
        starting, ready, ready_with_warning, ready_still_starting, ready_bench,
        check_battery_dark, check_px4_link, check_px4_preflight,
        recovering, check_with_recovery, armed_with_warning,
        drive_mode_selecting, drive_mode_rc, drive_mode_operator,
        drive_mode_failed, drive_mode_off, drive_mode_not_reported, armed_in_manual,
        network_home, network_rover, network_waiting_for_device, network_switching,
        network_reverted, network_none, network_armed, network_empty,
    )
}


def gate_answer(health: pb.RoverHealth, cmd_type: str,
                params: dict | None = None) -> tuple[bool, str]:
    """The backend gate's answer to a command for a rover that just sent `health`."""
    async def run() -> tuple[bool, str]:
        bus = EventBus()
        cache = TelemetryCache(bus, {})
        await bus.emit("evt.health", data=health)
        return await SafetyGate(cache, {}).check(cmd_type, params)
    return asyncio.run(run())


def arm_gate_answer(health: pb.RoverHealth) -> tuple[bool, str]:
    """The backend's answer to Arm for a rover that just sent `health`."""
    return gate_answer(health, "arm")


def network_gate_answer(health: pb.RoverHealth) -> tuple[bool, str]:
    """The backend's answer to a change of the Wi-Fi mode (to the rover's own network)."""
    return gate_answer(health, "set_network_mode", {"mode": "rover"})


def as_page_fixture() -> dict[str, dict]:
    """Every sample as the page receives it, with the gate's answers to it."""
    fixture = {}
    for name, build in SAMPLES.items():
        health = build()
        allowed, reason = arm_gate_answer(health)
        network_allowed, network_reason = network_gate_answer(health)
        fixture[name] = {
            "health": MessageToDict(health),
            "arm": {"allowed": allowed, "reason": reason},
            "set_network_mode": {"allowed": network_allowed, "reason": network_reason},
        }
    return fixture


def dumps() -> str:
    return json.dumps(as_page_fixture(), indent=2, sort_keys=True) + "\n"


if __name__ == "__main__":
    print(dumps(), end="")
