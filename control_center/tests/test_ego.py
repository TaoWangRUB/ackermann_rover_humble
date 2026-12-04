"""The ego view's data: rover/health/ego and rover/health/ego_costmap to the
page (cc/ego.py, /ws/ego, /api/ego, /ws/ego_costmap, /api/ego_costmap)."""
import asyncio
import base64
import json
import socket
import urllib.request
import zlib
from pathlib import Path

import pytest

from cc.dashboard_server import DashboardServer
from cc.ego import EGO_COSTMAP_TOPIC, EGO_TOPIC, costmap_to_dict, ego_to_dict
from cc.event_bus import EventBus
from cc.mqtt_receiver import MQTTReceiver
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import ego_samples

FIXTURE = Path(__file__).parent / "fixtures" / "ego_samples.json"
COSTMAP_FIXTURE = Path(__file__).parent / "fixtures" / "ego_costmap_samples.json"


# ── The JSON the page reads ──────────────────────────────────────────


def test_every_field_is_there_also_when_false_or_zero():
    # proto3 leaves false and zero out on the wire; the page gets them anyway.
    page = ego_to_dict(ego_samples.just_started())
    assert page["cmd"] == {"valid": False, "vx": 0.0, "wz": 0.0, "ageMs": -1, "topic": "/cmd_vel"}
    assert page["odom"] == {"valid": False, "vx": 0.0, "vy": 0.0, "wz": 0.0, "ageMs": -1,
                            "topic": "/t265/odom_base"}
    assert page["map"] == {"valid": False, "x": 0.0, "y": 0.0, "yaw": 0.0}
    assert page["goal"] == {"valid": False, "x": 0.0, "y": 0.0, "yaw": 0.0}
    assert page["globalPlan"] == {"status": "none", "ageMs": -1, "frameId": "", "x": [], "y": []}
    assert page["geometry"] is None
    assert page["costmapPose"] == {"valid": False, "frame": "", "x": 0.0, "y": 0.0, "yaw": 0.0}
    assert page["odomPose"] == {"valid": False, "frame": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}


def test_a_plan_the_rover_left_out_counts_as_none():
    ego = pb.EgoState(seq=3)
    page = ego_to_dict(ego)
    assert page["globalPlan"]["status"] == "none"
    assert page["localPlan"]["status"] == "none"
    assert page["localPlan"]["x"] == []


def test_positions_keep_millimetres():
    ego = ego_samples.navigating()
    page = ego_to_dict(ego)
    # float32 on the wire (0.45 arrives as 0.44999998...), millimetres on the page.
    assert page["cmd"]["vx"] == 0.45
    assert page["odom"]["vy"] == 0.004
    for value in page["globalPlan"]["x"] + page["globalPlan"]["y"]:
        assert value == round(value, 3)
    assert len(page["globalPlan"]["x"]) == len(page["globalPlan"]["y"]) == len(ego.global_plan.x)


def test_the_outline_from_the_urdf():
    geometry = ego_to_dict(ego_samples.navigating())["geometry"]
    assert geometry["robotName"] == "ackermann"
    assert geometry["wheelbaseM"] == 0.174
    assert geometry["maxSteerRad"] == 0.6
    assert geometry["body"] == {"minX": -0.063, "maxX": 0.237, "minY": -0.045, "maxY": 0.045}
    assert geometry["wheels"][0] == {"x": 0.174, "y": 0.072, "radius": 0.0385, "width": 0.03,
                                     "steerable": True}
    assert [w["steerable"] for w in geometry["wheels"]] == [True, True, False, False]


def test_an_outline_without_body_boxes_has_no_body():
    ego = ego_samples.navigating()
    ego.geometry.has_body = False
    assert ego_to_dict(ego)["geometry"]["body"] is None


def test_a_rover_without_urdf_sends_no_outline():
    assert ego_to_dict(ego_samples.no_urdf())["geometry"] is None


def test_a_full_plan_stays_small():
    # 300 points is the probe's limit for the global plan.
    ego = ego_samples.navigating()
    del ego.global_plan.x[:]
    del ego.global_plan.y[:]
    for i in range(300):
        ego.global_plan.x.append(i * 0.0337)
        ego.global_plan.y.append(-i * 0.0123)
    payload = json.dumps(ego_to_dict(ego), separators=(",", ":"))
    assert len(payload) < 8000


def test_the_page_fixtures_are_up_to_date():
    # ui/test/ego.test.js reads these files. Rewrite them with
    #   python -m tests.ego_samples
    assert json.loads(FIXTURE.read_text()) == json.loads(json.dumps(ego_samples.fixtures()))
    assert json.loads(COSTMAP_FIXTURE.read_text()) == json.loads(
        json.dumps(ego_samples.costmap_fixtures()))


# ── The costmap ──────────────────────────────────────────────────────


def test_the_rover_is_placed_in_the_costmaps_frame():
    page = ego_to_dict(ego_samples.navigating())
    assert page["costmapPose"] == {"valid": True, "frame": "odom", "x": 2.1, "y": -0.7, "yaw": 0.52}
    gone = ego_to_dict(ego_samples.costmap_gone())
    assert gone["costmapPose"]["valid"] is False
    assert gone["costmapPose"]["frame"] == "odom"


def test_the_odom_pose_does_not_depend_on_the_costmap():
    # The odom view and the driven trail use it, with or without Nav2.
    page = ego_to_dict(ego_samples.navigating())
    assert page["odomPose"] == {"valid": True, "frame": "odom", "x": 2.1, "y": -0.7, "yaw": 0.52}
    gone = ego_to_dict(ego_samples.costmap_gone())
    assert gone["odomPose"]["valid"] is True


def test_costmap_cells_are_the_rovers_zlib_as_base64():
    costmap = ego_samples.warehouse()
    page = costmap_to_dict(costmap)
    assert page["encoding"] == "zlib-classes-1"
    assert page["width"] == page["height"] == 160
    assert page["resolution"] == 0.05
    assert page["frameId"] == "odom"
    assert page["origin"] == {"x": -1.9, "y": -4.7, "yaw": 0.0}
    cells = zlib.decompress(base64.b64decode(page["cells"]))
    assert len(cells) == 160 * 160
    assert cells[0] == 3                       # the wall: obstacle at cell (0, 0)
    assert cells[2] == 2                       # too close
    assert cells[5] == 1                       # near
    assert cells[80 * 160 + 80] == 0           # the rover's own cell is free
    assert cells[100 * 160 + 96] == 3          # the box ahead
    assert cells[159 * 160 + 159] == 4         # the unknown corner
    assert set(cells) == {0, 1, 2, 3, 4}


def test_a_costmap_message_stays_small():
    # The budget from the bandwidth check: 1-3 KB per message at 1 Hz over the
    # rover's Wi-Fi; base64 adds a third.
    busy = json.dumps(costmap_to_dict(ego_samples.warehouse()), separators=(",", ":"))
    empty = json.dumps(costmap_to_dict(ego_samples.open_floor()), separators=(",", ":"))
    assert len(busy) < 3000, len(busy)
    assert len(empty) < 400, len(empty)


# ── MQTT: rover/health/ego reaches the bus ───────────────────────────


class _Message:
    def __init__(self, topic: str, payload: bytes) -> None:
        self.topic = topic
        self.payload = payload


def test_rover_health_ego_is_parsed_and_handed_on():
    received: list = []

    async def run() -> None:
        bus = EventBus()

        async def on_ego(data=None, **kwargs):
            received.append(data)

        bus.subscribe("evt.ego", on_ego)
        receiver = MQTTReceiver(bus, {})
        receiver._loop = asyncio.get_running_loop()
        payload = ego_samples.navigating().SerializeToString()
        # Paho calls this from its own thread.
        await asyncio.get_running_loop().run_in_executor(
            None, receiver._on_message, None, None, _Message(EGO_TOPIC, payload))
        for _ in range(50):
            if received:
                break
            await asyncio.sleep(0.01)

    asyncio.run(run())
    assert len(received) == 1
    assert received[0] == ego_samples.navigating()


def test_rover_health_ego_costmap_is_parsed_and_handed_on():
    received: list = []

    async def run() -> None:
        bus = EventBus()

        async def on_costmap(data=None, **kwargs):
            received.append(data)

        bus.subscribe("evt.ego_costmap", on_costmap)
        receiver = MQTTReceiver(bus, {})
        receiver._loop = asyncio.get_running_loop()
        payload = ego_samples.warehouse().SerializeToString()
        await asyncio.get_running_loop().run_in_executor(
            None, receiver._on_message, None, None, _Message(EGO_COSTMAP_TOPIC, payload))
        for _ in range(50):
            if received:
                break
            await asyncio.sleep(0.01)

    asyncio.run(run())
    assert len(received) == 1
    assert received[0] == ego_samples.warehouse()


def test_the_topics_are_under_rover_health_so_every_config_subscribes_to_them():
    assert EGO_TOPIC.startswith("rover/health/")
    assert EGO_COSTMAP_TOPIC.startswith("rover/health/")


# ── The page's endpoints ─────────────────────────────────────────────


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _get_json(url: str) -> dict:
    with urllib.request.urlopen(url, timeout=5) as response:
        return json.loads(response.read())


def test_ws_ego_replays_the_last_state_then_sends_each_new_one():
    websockets = pytest.importorskip("websockets")
    port = _free_port()

    async def run() -> tuple:
        bus = EventBus()
        dashboard = DashboardServer(bus, TelemetryCache(bus, {}), gateway=None, ack_tracker=None,
                                    cfg={"host": "127.0.0.1", "port": port})
        await dashboard.start()
        try:
            for _ in range(100):
                if dashboard._server.started:
                    break
                await asyncio.sleep(0.05)
            loop = asyncio.get_running_loop()
            before = await loop.run_in_executor(None, _get_json, f"http://127.0.0.1:{port}/api/ego")

            await bus.emit("evt.ego", data=ego_samples.navigating())
            async with websockets.connect(f"ws://127.0.0.1:{port}/ws/ego") as ws:
                replay = json.loads(await asyncio.wait_for(ws.recv(), 5))
                await bus.emit("evt.ego", data=ego_samples.idle())
                live = json.loads(await asyncio.wait_for(ws.recv(), 5))
            latest = await loop.run_in_executor(None, _get_json, f"http://127.0.0.1:{port}/api/ego")
            return before, replay, live, latest
        finally:
            await dashboard.stop()
            await dashboard._serve_task

    before, replay, live, latest = asyncio.run(run())
    assert before == {}
    assert replay == ego_to_dict(ego_samples.navigating())
    assert live == ego_to_dict(ego_samples.idle())
    assert latest == live


def test_a_client_that_went_away_is_dropped():
    class Gone:
        async def send_text(self, text: str) -> None:
            raise ConnectionError("closed")

    class Listening:
        def __init__(self) -> None:
            self.texts: list[str] = []

        async def send_text(self, text: str) -> None:
            self.texts.append(text)

    async def run() -> tuple:
        bus = EventBus()
        dashboard = DashboardServer(bus, TelemetryCache(bus, {}), gateway=None, ack_tracker=None,
                                    cfg={"host": "127.0.0.1", "port": 0})
        gone, listening = Gone(), Listening()
        dashboard._ego_ws_clients = {gone, listening}
        await bus.emit("evt.ego", data=ego_samples.reversing())
        return dashboard._ego_ws_clients, listening.texts, gone, listening

    clients, texts, gone, listening = asyncio.run(run())
    assert clients == {listening}
    assert [json.loads(t) for t in texts] == [ego_to_dict(ego_samples.reversing())]


def test_ws_ego_costmap_replays_the_last_one_then_sends_each_new_one():
    websockets = pytest.importorskip("websockets")
    port = _free_port()

    async def run() -> tuple:
        bus = EventBus()
        dashboard = DashboardServer(bus, TelemetryCache(bus, {}), gateway=None, ack_tracker=None,
                                    cfg={"host": "127.0.0.1", "port": port})
        await dashboard.start()
        try:
            for _ in range(100):
                if dashboard._server.started:
                    break
                await asyncio.sleep(0.05)
            loop = asyncio.get_running_loop()
            url = f"http://127.0.0.1:{port}/api/ego_costmap"
            before = await loop.run_in_executor(None, _get_json, url)

            await bus.emit("evt.ego_costmap", data=ego_samples.warehouse())
            async with websockets.connect(f"ws://127.0.0.1:{port}/ws/ego_costmap") as ws:
                replay = json.loads(await asyncio.wait_for(ws.recv(), 5))
                await bus.emit("evt.ego_costmap", data=ego_samples.open_floor())
                live = json.loads(await asyncio.wait_for(ws.recv(), 5))
            latest = await loop.run_in_executor(None, _get_json, url)
            return before, replay, live, latest
        finally:
            await dashboard.stop()
            await dashboard._serve_task

    before, replay, live, latest = asyncio.run(run())
    assert before == {}
    assert replay == costmap_to_dict(ego_samples.warehouse())
    assert live == costmap_to_dict(ego_samples.open_floor())
    assert latest == live
