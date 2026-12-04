"""Motion states (EgoState) and costmaps (EgoCostmap) a rover can send, for
the Control Center tests.

Each sample is an EgoState as rover_monitor's ego_probe publishes it on
rover/health/ego, or an EgoCostmap as on rover/health/ego_costmap. The rover
outline is the one ego_probe reads from the rover's URDF
(description_robot/models/ackermann_rover/ackermann_rover.urdf): wheelbase
0.174 m, collision cylinders 0.077 m across and 0.03 m wide at y = +-0.072 m,
steering limit 0.6 rad, body box 0.3 x 0.09 m. The costmaps are Nav2's local
costmap as configured (ackermann_nav2_bringup/config/nav2_params.yaml): a
rolling 8 x 8 m window at 5 cm in "odom".

The same samples, as the JSON the page receives (cc/ego.py), are stored in
fixtures/ego_samples.json and fixtures/ego_costmap_samples.json and read by
the page's tests (ui/test/ego.test.js), so the backend and the page are
tested against one set of messages. After changing a sample, cc/ego.py or
the proto, write the files again (from control_center/):

    python -m tests.ego_samples
"""
import json
import math
import zlib
from pathlib import Path
from typing import Callable

from cc.ego import costmap_to_dict, ego_to_dict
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


SAMPLES: dict[str, Callable[[], pb.EgoState]] = {
    "navigating": navigating,
    "idle": idle,
    "reversing": reversing,
    "no_map_position": no_map_position,
    "no_urdf": no_urdf,
    "costmap_gone": costmap_gone,
    "just_started": just_started,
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


def fixtures() -> dict:
    """Every motion state sample as the JSON the page receives on /ws/ego."""
    return {name: ego_to_dict(build()) for name, build in SAMPLES.items()}


def costmap_fixtures() -> dict:
    """Every costmap sample as the JSON the page receives on /ws/ego_costmap."""
    return {name: costmap_to_dict(build()) for name, build in COSTMAP_SAMPLES.items()}


if __name__ == "__main__":
    for file_name, data in (("ego_samples.json", fixtures()),
                            ("ego_costmap_samples.json", costmap_fixtures())):
        path = FIXTURES / file_name
        path.write_text(json.dumps(data, indent=1) + "\n")
        print(f"wrote {path}")
