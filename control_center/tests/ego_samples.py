"""Motion states (EgoState), costmaps (EgoCostmap) and semantic maps
(EgoSemanticMap) a rover can send, for the Control Center tests.

Each sample is an EgoState as rover_monitor's ego_probe publishes it on
rover/health/ego, an EgoCostmap as on rover/health/ego_costmap, or an
EgoSemanticMap as on rover/health/ego_semantic_map. The rover
outline is the one ego_probe reads from the rover's URDF
(description_robot/models/ackermann_rover/ackermann_rover.urdf): wheelbase
0.174 m, collision cylinders 0.077 m across and 0.03 m wide at y = +-0.072 m,
steering limit 0.6 rad, body box 0.3 x 0.09 m. The costmaps are Nav2's local
costmap as configured (ackermann_nav2_bringup/config/nav2_params.yaml): a
rolling 8 x 8 m window at 5 cm in "odom". The semantic map is a few outlines
of the hall course (course_map's lane map, frame "course"), one of each kind.

The same samples, as the JSON the page receives (cc/ego.py), are stored in
fixtures/ego_samples.json, fixtures/ego_costmap_samples.json and
fixtures/ego_semantic_map_samples.json and read by the page's tests
(ui/test/ego.test.js), so the backend and the page are tested against one set
of messages. After changing a sample, cc/ego.py or the proto, write the files
again (from control_center/):

    python -m tests.ego_samples
"""
import json
import math
import zlib
from pathlib import Path
from typing import Callable

from cc.ego import costmap_to_dict, ego_to_dict, semantic_map_to_dict
from proto import rover_health_pb2 as pb

BASE_FRAME = "ackermann/base_link"
COSTMAP_FRAME = "odom"
FIXTURES = Path(__file__).parent / "fixtures"

# Where the rover stands in "odom" in the samples that have a costmap.
ODOM_X, ODOM_Y, ODOM_YAW = 2.1, -0.7, 0.52
# Nav2's local costmap: 8 x 8 m at 5 cm, rolling with the rover.
COSTMAP_CELLS = 160
COSTMAP_RESOLUTION = 0.05
COSTMAP_ORIGIN = (ODOM_X - 4.0, ODOM_Y - 4.0)

FREE, NEAR, TOO_CLOSE, OBSTACLE, UNKNOWN = 0, 1, 2, 3, 4


def _geometry(ego: pb.EgoState) -> None:
    geometry = ego.geometry
    geometry.robot_name = "ackermann"
    for x, y, steerable in ((0.174, 0.072, True), (0.174, -0.072, True),
                            (0.0, 0.072, False), (0.0, -0.072, False)):
        geometry.wheels.add(x=x, y=y, radius=0.0385, width=0.03, steerable=steerable)
    geometry.has_body = True
    geometry.body_min_x, geometry.body_max_x = -0.063, 0.237
    geometry.body_min_y, geometry.body_max_y = -0.045, 0.045
    geometry.wheelbase_m = 0.174
    geometry.max_steer_rad = 0.6


def _arc(path: pb.EgoPath, radius: float, length: float, step: float, frame: str) -> None:
    """A left turn of `radius` starting at the rear axle, heading forward."""
    count = int(length / step) + 1
    for i in range(count):
        s = min(i * step, length)
        path.x.append(radius * math.sin(s / radius))
        path.y.append(radius * (1.0 - math.cos(s / radius)))
    path.status = "ok"
    path.frame_id = frame


def _base(seq: int = 412) -> pb.EgoState:
    ego = pb.EgoState(seq=seq, timestamp=1796000000000, base_frame=BASE_FRAME,
                      cmd_topic="/cmd_vel", odom_topic="/t265/odom_base")
    _geometry(ego)
    ego.odom_valid = True
    ego.odom_age_ms = 21
    ego.cmd_age_ms = -1
    ego.global_plan.status = "none"
    ego.global_plan.age_ms = -1
    ego.local_plan.status = "none"
    ego.local_plan.age_ms = -1
    # Nav2 is up: its local costmap is there, and the rover is placed in it.
    ego.costmap_pose_valid = True
    ego.costmap_frame = COSTMAP_FRAME
    ego.costmap_x, ego.costmap_y, ego.costmap_yaw = ODOM_X, ODOM_Y, ODOM_YAW
    # The odometry places the rover in "odom" whether or not Nav2 is up.
    ego.odom_pose_valid = True
    ego.odom_frame = "odom"
    ego.odom_pose_x, ego.odom_pose_y, ego.odom_pose_yaw = ODOM_X, ODOM_Y, ODOM_YAW
    return ego


def navigating() -> pb.EgoState:
    """Nav2 drives to a goal 3.2 m ahead and to the left; MPPI's trajectory bends with it."""
    ego = _base()
    ego.cmd_valid = True
    ego.cmd_vx, ego.cmd_wz, ego.cmd_age_ms = 0.45, 0.3, 64
    ego.odom_vx, ego.odom_vy, ego.odom_wz = 0.41, 0.004, 0.26
    ego.map_valid = True
    ego.map_x, ego.map_y, ego.map_yaw = 1.25, -0.4, 0.52
    _arc(ego.global_plan, radius=4.0, length=3.4, step=0.05, frame="map")
    ego.global_plan.age_ms = 380
    _arc(ego.local_plan, radius=1.5, length=0.9, step=0.045, frame="odom")
    ego.local_plan.age_ms = 70
    ego.goal_valid = True
    ego.goal_x, ego.goal_y = ego.global_plan.x[-1], ego.global_plan.y[-1]
    ego.goal_yaw = 3.4 / 4.0
    return ego


def idle() -> pb.EgoState:
    """Parked: the last command was a stop 12 s ago, no plan."""
    ego = _base()
    ego.cmd_vx, ego.cmd_wz, ego.cmd_age_ms = 0.0, 0.0, 12000
    ego.map_valid = True
    ego.map_x, ego.map_y, ego.map_yaw = 1.25, -0.4, 0.52
    ego.global_plan.age_ms = 61000
    ego.local_plan.age_ms = 60500
    return ego


def reversing() -> pb.EgoState:
    """Manual drive backwards, turning: the arcs point behind the rover."""
    ego = _base()
    ego.cmd_valid = True
    ego.cmd_vx, ego.cmd_wz, ego.cmd_age_ms = -0.3, 0.2, 120
    ego.odom_vx, ego.odom_vy, ego.odom_wz = -0.27, -0.01, 0.18
    return ego


def no_map_position() -> pb.EgoState:
    """A plan exists in "map", but SLAM gives no map position yet."""
    ego = navigating()
    ego.map_valid = False
    ego.map_x = ego.map_y = ego.map_yaw = 0.0
    del ego.global_plan.x[:]
    del ego.global_plan.y[:]
    ego.global_plan.status = "no_transform"
    ego.goal_valid = False
    ego.goal_x = ego.goal_y = ego.goal_yaw = 0.0
    return ego


def no_urdf() -> pb.EgoState:
    """robot_state_publisher is not running: no outline from the URDF."""
    ego = reversing()
    ego.ClearField("geometry")
    return ego


def costmap_gone() -> pb.EgoState:
    """Nav2 stopped updating its costmap: the pose is invalid, the frame still known."""
    ego = idle()
    ego.costmap_pose_valid = False
    ego.costmap_x = ego.costmap_y = ego.costmap_yaw = 0.0
    return ego


def just_started() -> pb.EgoState:
    """The probe has heard nothing yet: no command, no odometry, no URDF."""
    ego = pb.EgoState(seq=1, timestamp=1796000000000, base_frame=BASE_FRAME,
                      cmd_topic="/cmd_vel", odom_topic="/t265/odom_base")
    ego.cmd_age_ms = -1
    ego.odom_age_ms = -1
    ego.global_plan.status = "none"
    ego.global_plan.age_ms = -1
    ego.local_plan.status = "none"
    ego.local_plan.age_ms = -1
    ego.odom_frame = "odom"  # always named; the pose is invalid until TF has it
    return ego


# ── On a course ──────────────────────────────────────────────────────
# The hall course from course_map, placed in the map as in the user's session
# of 2026-12-09: map -> course = (1.52 m, -0.99 m, 19.8 deg); odom = map.
COURSE_FRAME = "course"
COURSE_IN_MAP = (1.52, -0.99, math.radians(19.8))
# The checksum the rover would send for the sample map (any non-zero number).
COURSE_MAP_ID = 2865183022
# The rover on the east arc of the loop's outer lane (radius 2.2 m around
# (2.5, 0)), 60 degrees before its lowest point, heading 30 degrees left of
# the course's x axis.
COURSE_POSE = (2.5 + 2.2 * math.cos(math.radians(-60)), 2.2 * math.sin(math.radians(-60)),
               math.radians(30))


def course_to_map(x: float, y: float, yaw: float) -> tuple[float, float, float]:
    """A pose in the course frame -> the same pose in the map frame."""
    cx, cy, cyaw = COURSE_IN_MAP
    c, s = math.cos(cyaw), math.sin(cyaw)
    return cx + c * x - s * y, cy + s * x + c * y, cyaw + yaw


def on_course() -> pb.EgoState:
    """Driving along the loop: the rover holds the course map and is placed on it."""
    ego = navigating()
    mx, my, myaw = course_to_map(*COURSE_POSE)
    ego.map_x, ego.map_y, ego.map_yaw = mx, my, myaw
    ego.odom_pose_x, ego.odom_pose_y, ego.odom_pose_yaw = mx, my, myaw
    ego.costmap_x, ego.costmap_y, ego.costmap_yaw = mx, my, myaw
    ego.semantic_map_pose_valid = True
    ego.semantic_map_frame = COURSE_FRAME
    ego.semantic_map_id = COURSE_MAP_ID
    ego.semantic_map_x, ego.semantic_map_y, ego.semantic_map_yaw = COURSE_POSE
    return ego


def course_not_placed() -> pb.EgoState:
    """The rover holds the course map but has not seen enough markers to place it."""
    ego = on_course()
    ego.semantic_map_pose_valid = False
    ego.semantic_map_x = ego.semantic_map_y = ego.semantic_map_yaw = 0.0
    return ego


SAMPLES: dict[str, Callable[[], pb.EgoState]] = {
    "navigating": navigating,
    "idle": idle,
    "reversing": reversing,
    "no_map_position": no_map_position,
    "no_urdf": no_urdf,
    "costmap_gone": costmap_gone,
    "just_started": just_started,
    "on_course": on_course,
    "course_not_placed": course_not_placed,
}


# ── Costmaps ─────────────────────────────────────────────────────────


def _costmap(classes: bytes, seq: int = 97, age_ms: int = 410) -> pb.EgoCostmap:
    costmap = pb.EgoCostmap(seq=seq, timestamp=1796000000400, source_topic="/local_costmap/costmap",
                            frame_id=COSTMAP_FRAME, resolution=COSTMAP_RESOLUTION,
                            width=COSTMAP_CELLS, height=COSTMAP_CELLS, age_ms=age_ms)
    costmap.origin_x, costmap.origin_y = COSTMAP_ORIGIN
    costmap.origin_yaw = 0.0
    costmap.encoding = "zlib-classes-1"
    costmap.cells = zlib.compress(classes)
    return costmap


def warehouse() -> pb.EgoCostmap:
    """A wall along the costmap's low-x edge with its inflation bands, a box
    0.8 m ahead of the rover (cells x 92-100, y 96-104 around the rover at
    (80, 80)), the far corner unknown."""
    cells = bytearray(COSTMAP_CELLS * COSTMAP_CELLS)

    def put(x: int, y: int, value: int) -> None:
        cells[y * COSTMAP_CELLS + x] = value

    for y in range(COSTMAP_CELLS):
        put(0, y, OBSTACLE)
        put(1, y, OBSTACLE)
        put(2, y, TOO_CLOSE)
        put(3, y, TOO_CLOSE)
        for x in range(4, 8):
            put(x, y, NEAR)
    for y in range(92, 109):
        for x in range(88, 105):
            put(x, y, NEAR)
    for y in range(94, 107):
        for x in range(90, 103):
            put(x, y, TOO_CLOSE)
    for y in range(96, 105):
        for x in range(92, 101):
            put(x, y, OBSTACLE)
    for y in range(140, COSTMAP_CELLS):
        for x in range(120, COSTMAP_CELLS):
            put(x, y, UNKNOWN)
    return _costmap(bytes(cells))


def open_floor() -> pb.EgoCostmap:
    """Nothing within 4 m: every cell free. The smallest message there is."""
    return _costmap(bytes(COSTMAP_CELLS * COSTMAP_CELLS), seq=98, age_ms=120)


COSTMAP_SAMPLES: dict[str, Callable[[], pb.EgoCostmap]] = {
    "warehouse": warehouse,
    "open_floor": open_floor,
}


# ── Semantic maps ────────────────────────────────────────────────────

WHITE, YELLOW, RED = 0xEBEBE6, 0xEBBE1E, 0xD72D28


def _shape(semantic_map: pb.EgoSemanticMap, kind: str, points: list, label: str = "",
           rgb: int = 0, width: float = 0.0) -> None:
    shape = semantic_map.shapes.add(kind=kind, label=label, rgb=rgb, width=width)
    for x, y in points:
        shape.xy.extend([x, y])


def _closed(points: list) -> list:
    return [*points, points[0]]


def hall_course() -> pb.EgoSemanticMap:
    """One outline of each kind from the hall course (course_map's lane map):
    the hall, painted lines, a stop line, a lane centre, a turn through a
    junction, a parking bay, a pillar, a marker, a named place and a kind the
    page does not know."""
    semantic_map = pb.EgoSemanticMap(id=COURSE_MAP_ID, timestamp=1796000000600,
                                     source_topic="/semantic_map/markers", frame_id=COURSE_FRAME)
    _shape(semantic_map, "floor", _closed([(-5.9, -3.45), (5.9, -3.45), (5.9, 4.0), (-5.9, 4.0)]),
           label="hall")
    # The loop's outer edge along the bottom straight, and one dash of its
    # yellow centre line.
    _shape(semantic_map, "line", [(-2.5, -2.4), (2.5, -2.4)], rgb=WHITE, width=0.02)
    _shape(semantic_map, "line", [(-2.5, -2.0), (-2.3, -2.0)], rgb=YELLOW, width=0.02)
    # J1's stop line across the side road's lane towards the loop.
    _shape(semantic_map, "stop_line", [(0.6, -1.08), (1.0, -1.08)], rgb=RED, width=0.04)
    # The bottom lane, driven to the east (loop/F0).
    _shape(semantic_map, "lane_centre", [(-2.5, -2.2), (-1.2, -2.2), (0.1, -2.2)])
    # Into the side road at J1 (J1/through_left), coarsely.
    _shape(semantic_map, "junction_path", [(0.1, -2.2), (0.9, -1.9), (1.2, -1.1)])
    _shape(semantic_map, "bay", _closed([(0.05, 2.4), (-0.6, 2.4), (-0.6, 2.72), (0.05, 2.72)]),
           label="P1")
    _shape(semantic_map, "obstacle",
           _closed([(-0.45, 0.15), (-0.75, 0.15), (-0.75, -0.15), (-0.45, -0.15)]), label="pillar_c")
    # Marker 7 at (-1.0, 3.05) facing -1.045 rad: its plate's side edges,
    # 0.1 m either side of the centre across the facing direction.
    facing = -1.045452
    across = (-math.sin(facing), math.cos(facing))
    _shape(semantic_map, "marker", [(-1.0 - 0.1 * across[0], 3.05 - 0.1 * across[1]),
                                    (-1.0 + 0.1 * across[0], 3.05 + 0.1 * across[1])], label="7")
    # The start place: its position and a point 0.25 m ahead of it.
    _shape(semantic_map, "place", [(-2.3, -2.2), (-2.05, -2.2)], label="start")
    _shape(semantic_map, "speed_bump", [(1.0, 0.5), (1.4, 0.5)], label="bump")
    return semantic_map


def malformed_shapes() -> pb.EgoSemanticMap:
    """The hall course with outlines the page cannot draw: an odd number of
    coordinates, a single point, none, and a coordinate that is not a number."""
    semantic_map = hall_course()
    semantic_map.shapes.add(kind="line", label="odd", xy=[1.0, 2.0, 3.0])
    semantic_map.shapes.add(kind="line", label="one point", xy=[1.0, 2.0])
    semantic_map.shapes.add(kind="bay", label="empty")
    semantic_map.shapes.add(kind="line", label="nan", xy=[0.0, 0.0, math.nan, 1.0])
    return semantic_map


SEMANTIC_MAP_SAMPLES: dict[str, Callable[[], pb.EgoSemanticMap]] = {
    "hall_course": hall_course,
}


def fixtures() -> dict:
    """Every motion state sample as the JSON the page receives on /ws/ego."""
    return {name: ego_to_dict(build()) for name, build in SAMPLES.items()}


def costmap_fixtures() -> dict:
    """Every costmap sample as the JSON the page receives on /ws/ego_costmap."""
    return {name: costmap_to_dict(build()) for name, build in COSTMAP_SAMPLES.items()}


def semantic_map_fixtures() -> dict:
    """Every semantic map sample as the JSON the page receives on /ws/ego_semantic_map."""
    return {name: semantic_map_to_dict(build()) for name, build in SEMANTIC_MAP_SAMPLES.items()}


if __name__ == "__main__":
    for file_name, data in (("ego_samples.json", fixtures()),
                            ("ego_costmap_samples.json", costmap_fixtures()),
                            ("ego_semantic_map_samples.json", semantic_map_fixtures())):
        path = FIXTURES / file_name
        path.write_text(json.dumps(data, indent=1) + "\n")
        print(f"wrote {path}")
