"""Gazebo's true pose of the rover's base_link in the course frame, and the boxes.

Reads /world/<world>/pose/info (gz.transport13, gz.msgs10) as course_map's
scripts/lane_deviation.py does: the rover model's frame is base_link (the rear axle
centre), so the model's pose is base_link's; if the model lists a link <model>/base_link
with an offset, the offset is applied. The pose is turned into the course frame through
the course's sim.world_pose. Roll and pitch are the model's.

GazeboWorld spawns and removes the scenario's boxes through the world's create and remove
services, each request in a process of its own (see _request). Both need the session's
Gazebo partition (GZ_PARTITION, GZ_IP) in the environment before the first gz node is made.

Without this feed the runner does not run, which also keeps it off a real rover.
"""

import math
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, FrozenSet, Optional, Tuple

from course_map.lane_deviation import compose, to_frame

from .entities import box_sdf
from .scenario import ENTITY_PREFIX, Entity

MODEL = 'ackermann'


@dataclass
class TruthState:
    sim_t: float                      # Gazebo's sim time of the message (s)
    wall_t: float                     # monotonic wall time it arrived
    x: float                          # base_link in the course frame
    y: float
    yaw: float
    roll: float                       # rad
    pitch: float
    names: FrozenSet[str] = frozenset()                   # every name in the message
    entities: Dict[str, Tuple[float, float, float]] = field(default_factory=dict)  # scenario boxes by id


def quat_rpy(q) -> Tuple[float, float, float]:
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class GazeboTruth:
    """Latest true pose from Gazebo (thread-safe; the gz callback runs in its own thread)."""

    def __init__(self, world: str, course_in_world: Tuple[float, float, float], model: str = MODEL,
                 clock: Callable[[], float] = time.monotonic):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node, SubscribeOptions
        self.world = world
        self.topic = f'/world/{world}/pose/info'
        self._wp = course_in_world
        self._model = model
        self._link = f'{model}/base_link'
        self._clock = clock
        self._lock = threading.Lock()
        self._latest: Optional[TruthState] = None
        self.link_offset: Optional[Tuple[float, float, float]] = None
        self.messages = 0
        self.node = Node()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 100   # Gazebo sends far more; 100 per wall second is plenty for 20 Hz of sim time
        if not self.node.subscribe(Pose_V, self.topic, self._on_pose, opts):
            raise RuntimeError(f'cannot subscribe to {self.topic}')

    def _on_pose(self, msg):
        model = None
        boxes = {}
        names = []
        for p in msg.pose:
            names.append(p.name)
            if p.name == self._model:
                model = p
            elif p.name == self._link and self.link_offset is None:
                # Links are given relative to their model.
                _, _, lyaw = quat_rpy(p.orientation)
                self.link_offset = (p.position.x, p.position.y, lyaw)
            elif p.name.startswith(ENTITY_PREFIX):
                _, _, byaw = quat_rpy(p.orientation)
                boxes[p.name[len(ENTITY_PREFIX):]] = to_frame(self._wp, p.position.x, p.position.y, byaw)
        if model is None:
            return
        roll, pitch, yaw = quat_rpy(model.orientation)
        mx, my = model.position.x, model.position.y
        if self.link_offset is not None:
            mx, my, yaw = compose((mx, my, yaw), self.link_offset)
        x, y, cyaw = to_frame(self._wp, mx, my, yaw)
        st = TruthState(sim_t=msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, wall_t=self._clock(),
                        x=x, y=y, yaw=cyaw, roll=roll, pitch=pitch, names=frozenset(names), entities=boxes)
        with self._lock:
            self._latest = st
            self.messages += 1

    def latest(self) -> Optional[TruthState]:
        with self._lock:
            return self._latest

    def close(self):
        try:
            self.node.unsubscribe(self.topic)
        except Exception:   # noqa: BLE001 - closing must not fail the result
            pass


class WorldError(RuntimeError):
    pass


# One service request, run by _request in a child process; prints ANSWER true|false|none.
_REQUEST_CHILD = r"""
import sys
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
kind, service, timeout_ms = sys.argv[1], sys.argv[2], int(sys.argv[3])
req = {'create': EntityFactory, 'remove': Entity}[kind]()
req.ParseFromString(sys.stdin.buffer.read())
ok, rep = Node().request(service, req, type(req), Boolean, timeout_ms)
print('ANSWER', ('true' if rep.data else 'false') if ok else 'none', flush=True)
"""


class GazeboWorld:
    """Spawns and removes the scenario's boxes (static models) in the running world."""

    def __init__(self, world: str, course_in_world: Tuple[float, float, float]):
        self.world = world
        self._wp = course_in_world

    @staticmethod
    def _request(kind: str, service: str, req, timeout_ms: int) -> Optional[bool]:
        """The service's answer, None without one. In a child process: gz.transport13's Python
        request() keeps the GIL while it waits, and the transport thread that would deliver the
        answer first has to hand the runner's pose subscription its messages, which needs the
        GIL; in the runner's own process every request therefore ran into its timeout."""
        try:
            p = subprocess.run([sys.executable, '-c', _REQUEST_CHILD, kind, service, str(timeout_ms)],
                               input=req.SerializeToString(), capture_output=True,
                               timeout=timeout_ms / 1000.0 + 15.0)
        except subprocess.TimeoutExpired:
            return None
        for line in p.stdout.decode(errors='replace').splitlines():
            if line.startswith('ANSWER '):
                return {'true': True, 'false': False}.get(line.split()[1])
        return None

    def spawn(self, entity: Entity, timeout_ms: int = 5000) -> None:
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        req = EntityFactory()
        req.sdf = box_sdf(entity, self._wp)
        req.name = entity.model_name
        req.allow_renaming = False
        answer = self._request('create', f'/world/{self.world}/create', req, timeout_ms)
        if not answer:
            raise WorldError(f'Gazebo did not create {entity.model_name} (service /world/{self.world}/create '
                             f'{"answered false" if answer is False else "did not answer"})')

    def remove(self, model_name: str, timeout_ms: int = 5000) -> None:
        from gz.msgs10.entity_pb2 import Entity as GzEntity
        req = GzEntity()
        req.name = model_name
        req.type = GzEntity.MODEL
        answer = self._request('remove', f'/world/{self.world}/remove', req, timeout_ms)
        if not answer:
            raise WorldError(f'Gazebo did not remove {model_name} (service /world/{self.world}/remove '
                             f'{"answered false" if answer is False else "did not answer"})')
