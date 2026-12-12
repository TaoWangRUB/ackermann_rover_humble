"""The ego view's data: rover/health/ego, rover/health/ego_costmap and
rover/health/ego_semantic_map to the page (cc/ego.py, /ws/ego, /api/ego,
/ws/ego_costmap, /api/ego_costmap, /ws/ego_semantic_map,
/api/ego_semantic_map)."""
import asyncio
import base64
import json
import math
import socket
import urllib.request
import zlib
from pathlib import Path

import pytest

from cc.dashboard_server import DashboardServer
from cc.ego import (EGO_COSTMAP_TOPIC, EGO_SEMANTIC_MAP_TOPIC, EGO_TOPIC, costmap_to_dict, ego_to_dict,
                    semantic_map_to_dict)
from cc.event_bus import EventBus
from cc.mqtt_receiver import MQTTReceiver
from cc.telemetry_cache import TelemetryCache
from proto import rover_health_pb2 as pb
from tests import ego_samples

FIXTURE = Path(__file__).parent / "fixtures" / "ego_samples.json"
COSTMAP_FIXTURE = Path(__file__).parent / "fixtures" / "ego_costmap_samples.json"
SEMANTIC_MAP_FIXTURE = Path(__file__).parent / "fixtures" / "ego_semantic_map_samples.json"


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
    # A rover without a semantic map (and every rover software before it).
    assert page["semanticMapPose"] == {"valid": False, "frame": "", "id": 0, "x": 0.0, "y": 0.0,
                                       "yaw": 0.0}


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
    assert json.loads(SEMANTIC_MAP_FIXTURE.read_text()) == json.loads(
        json.dumps(ego_samples.semantic_map_fixtures()))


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


# ── The semantic map ─────────────────────────────────────────────────


def test_the_rover_is_placed_in_the_semantic_maps_frame():
    page = ego_to_dict(ego_samples.on_course())
    x, y, yaw = ego_samples.COURSE_POSE
    assert page["semanticMapPose"] == {
        "valid": True, "frame": "course", "id": ego_samples.COURSE_MAP_ID,
        "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3)}
    # Millimetres and thousandths of a radian, like the other poses.
    assert page["semanticMapPose"]["x"] == 3.6
    assert page["semanticMapPose"]["y"] == -1.905
    assert page["semanticMapPose"]["yaw"] == 0.524


def test_a_map_the_rover_cannot_place_yet_keeps_its_frame_and_id():
    pose = ego_to_dict(ego_samples.course_not_placed())["semanticMapPose"]
    assert pose == {"valid": False, "frame": "course", "id": ego_samples.COURSE_MAP_ID,
                    "x": 0.0, "y": 0.0, "yaw": 0.0}


def test_the_course_samples_agree_across_frames():
    # map -> course = (1.52, -0.99, 19.8 deg), odom = map: the rover's map pose
    # is its course pose moved by that transform.
    page = ego_to_dict(ego_samples.on_course())
    course, mapped = page["semanticMapPose"], page["map"]
    angle = math.radians(19.8)
    assert mapped["x"] == pytest.approx(
        1.52 + math.cos(angle) * course["x"] - math.sin(angle) * course["y"], abs=2e-3)
    assert mapped["y"] == pytest.approx(
        -0.99 + math.sin(angle) * course["x"] + math.cos(angle) * course["y"], abs=2e-3)
    assert mapped["yaw"] == pytest.approx(course["yaw"] + angle, abs=2e-3)
    assert page["odomPose"]["x"] == mapped["x"] and page["costmapPose"]["y"] == mapped["y"]


def test_semantic_map_shapes_as_the_page_draws_them():
    page = semantic_map_to_dict(ego_samples.hall_course())
    assert page["id"] == ego_samples.COURSE_MAP_ID
    assert page["timestamp"] == 1796000000600
    assert page["sourceTopic"] == "/semantic_map/markers"
    assert page["frameId"] == "course"
    kinds = [shape["kind"] for shape in page["shapes"]]
    assert kinds == ["floor", "line", "line", "stop_line", "lane_centre", "junction_path", "bay",
                     "obstacle", "marker", "place", "speed_bump"]
    floor = page["shapes"][0]
    assert floor["label"] == "hall"
    # Closed: the last point repeats the first.
    assert floor["points"][0] == floor["points"][-1] == [-5.9, -3.45]
    edge = page["shapes"][1]
    # float32 on the wire (0.02 arrives as 0.0199999...), millimetres on the page.
    assert edge == {"kind": "line", "label": "", "colour": "#ebebe6", "width": 0.02,
                    "points": [[-2.5, -2.4], [2.5, -2.4]]}
    assert page["shapes"][2]["colour"] == "#ebbe1e"
    assert page["shapes"][3]["colour"] == "#d72d28"
    assert page["shapes"][3]["width"] == 0.04
    # A kind without a colour or width says so plainly.
    assert page["shapes"][4]["colour"] == "#000000"
    assert page["shapes"][4]["width"] == 0.0
    marker = page["shapes"][8]
    assert marker["label"] == "7"
    for shape in page["shapes"]:
        for x, y in shape["points"]:
            assert x == round(x, 3) and y == round(y, 3)


def test_the_colour_is_six_hex_digits_whatever_the_rover_puts_above_them():
    semantic_map = pb.EgoSemanticMap(id=1, frame_id="course")
    semantic_map.shapes.add(kind="line", rgb=0x00000A, xy=[0, 0, 1, 0])
    semantic_map.shapes.add(kind="line", rgb=0xFF123456, xy=[0, 0, 1, 0])
    colours = [shape["colour"] for shape in semantic_map_to_dict(semantic_map)["shapes"]]
    assert colours == ["#00000a", "#123456"]


def test_a_shape_the_page_cannot_draw_is_dropped_not_the_map():
    page = semantic_map_to_dict(ego_samples.malformed_shapes())
    good = semantic_map_to_dict(ego_samples.hall_course())
    # The odd one, the single point, the empty one and the NaN are gone; the
    # rest is the map as it was.
    assert page["shapes"] == good["shapes"]
    assert page["id"] == good["id"]
    # Valid JSON for the browser: no NaN or Infinity left anywhere.
    json.dumps(page, allow_nan=False)


def test_a_width_that_is_not_a_number_counts_as_not_given():
    semantic_map = pb.EgoSemanticMap(id=1, frame_id="course")
    semantic_map.shapes.add(kind="line", width=math.inf, xy=[0, 0, 1, 0])
    semantic_map.shapes.add(kind="line", width=-0.02, xy=[0, 0, 1, 0])
    assert [shape["width"] for shape in semantic_map_to_dict(semantic_map)["shapes"]] == [0.0, 0.0]


def test_rover_health_ego_semantic_map_is_parsed_and_handed_on():
    received: list = []

    async def run() -> None:
        bus = EventBus()

        async def on_semantic_map(data=None, **kwargs):
            received.append(data)

        bus.subscribe("evt.ego_semantic_map", on_semantic_map)
        receiver = MQTTReceiver(bus, {})
        receiver._loop = asyncio.get_running_loop()
        payload = ego_samples.hall_course().SerializeToString()
        await asyncio.get_running_loop().run_in_executor(
            None, receiver._on_message, None, None, _Message(EGO_SEMANTIC_MAP_TOPIC, payload))
        for _ in range(50):
            if received:
                break
            await asyncio.sleep(0.01)

    asyncio.run(run())
    assert len(received) == 1
    assert received[0] == ego_samples.hall_course()


def test_the_semantic_map_topic_is_under_rover_health_too():
    assert EGO_SEMANTIC_MAP_TOPIC == "rover/health/ego_semantic_map"


def test_ws_ego_semantic_map_sends_the_cached_map_on_connect_then_each_new_one():
    websockets = pytest.importorskip("websockets")
    port = _free_port()
    renamed = ego_samples.hall_course()
    renamed.id = 12345
    del renamed.shapes[1:]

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
            url = f"http://127.0.0.1:{port}/api/ego_semantic_map"
            before = await loop.run_in_executor(None, _get_json, url)

            # The map arrived before the page connected: the page gets it at once.
            await bus.emit("evt.ego_semantic_map", data=ego_samples.hall_course())
            async with websockets.connect(f"ws://127.0.0.1:{port}/ws/ego_semantic_map") as ws:
                cached = json.loads(await asyncio.wait_for(ws.recv(), 5))
                await bus.emit("evt.ego_semantic_map", data=renamed)
                live = json.loads(await asyncio.wait_for(ws.recv(), 5))
            latest = await loop.run_in_executor(None, _get_json, url)
            return before, cached, live, latest
        finally:
            await dashboard.stop()
            await dashboard._serve_task

    before, cached, live, latest = asyncio.run(run())
    assert before == {}
    assert cached == semantic_map_to_dict(ego_samples.hall_course())
    assert live == semantic_map_to_dict(renamed)
    assert live["id"] == 12345 and len(live["shapes"]) == 1
    assert latest == live


def test_no_semantic_map_leaves_the_other_endpoints_as_they_were():
    # A rover without a semantic map (older software): the ego JSON only
    # gains the empty semanticMapPose block, everything else is unchanged.
    page = ego_to_dict(ego_samples.navigating())
    assert page["semanticMapPose"] == {"valid": False, "frame": "", "id": 0, "x": 0.0, "y": 0.0,
                                       "yaw": 0.0}
    without = {key: value for key, value in page.items() if key != "semanticMapPose"}
    assert set(without) == {"seq", "timestamp", "baseFrame", "cmd", "odom", "map", "globalPlan",
                            "localPlan", "goal", "geometry", "costmapPose", "odomPose"}
