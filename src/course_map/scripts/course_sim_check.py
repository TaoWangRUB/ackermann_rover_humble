#!/usr/bin/env python3
"""Simulation check of the course map (course_map) in the course's hall.

Runs INSIDE the dev container (host side: scripts/check_course_sim.sh).
Each session starts robot_bringup headless on an isolated DDS domain, runs
several cases on it, compares with Gazebo's true pose and stops everything
again. The poses come from the course's places (config/courses/hall.yaml):
the start (sim.start, where the launch spawns the rover), goal_east (on a
curve), stop_J2 (before a stop line), check_blind, check_one_a and
check_one_b (what they see is checked in test_course_lanes.py).

Session "start" (rover spawned at start by the launch):
  rest            upright (roll and pitch within 2 deg) for 10 s, at the start
                  place (3 cm) and heading along its lane (1 deg).
  two_markers     markers 1 and 2 in view: initialised within 5 s of RTAB-Map's
                  first update, no course frame before; pose on the course
                  within 5 cm and 3 deg standing and after the odom_origin
                  move; localiser below 1 % of a core (wall-time twin), no
                  image subscription.
  odom_origin     the sim odometry starts at zero with the real spawn yaw: the
                  relay takes x, y and yaw of its first sample away (z, roll,
                  pitch pass through); a move of 0.3 m ahead and 30 deg left
                  then reads (0.3, 0, 30 deg).
  lane_projection painted line points 0.3-1.5 m ahead projected into the camera
                  image with Gazebo's true pose, at start (straight), goal_east
                  (curve) and stop_J2 (before the stop line): at least 90 % on
                  pixels of the line's colour within 3 px. Annotated frames in
                  <out>/frames.
  visibility      farthest distance at which each line type is still found
                  (edge, centre dashes from the start frame; stop line from a
                  row of poses before it). A table, no pass or fail.
Session "blind" (spawned at check_blind):
  no_marker       no marker in view for 20 s: not initialised, no course frame.
  one_then_two    at check_one_a only marker 18: not initialised; at
                  check_one_b only marker 4: initialised (both landmarks are
                  in RTAB-Map's graph), pose within budget; then RTAB-Map is
                  reset: not initialised again, no course frame.
Session "lap" (spawned at start):
  lap             set_pose along the start lane's centre line (lane map) once
                  round the loop, steps of at most 0.25 m and 15 deg: course
                  pose error at every step (target 5 cm, 3 deg), loop
                  closures, proximity links, landmark closures, warnings and
                  errors in the launch log.
  loop_closure    after the lap, back at start: RTAB-Map closed a loop (or a
                  proximity link) and the localiser stayed initialised, the
                  landmarks are still in /labels, pose within budget.
Session "off" (no course, default world, as before the course map):
  off_default     no course_localizer, marker detection off; node list and
                  RTAB-Map parameters compared with --reference when given.

The rover cannot drive without PX4 SITL; moves are Gazebo set_pose calls
(the odometry follows). The RTAB-Map database is a throwaway file in the
output directory; the user's /workspace/.rtabmap/rover.db is only hashed
before and after.

With --gui Gazebo opens its window (on $DISPLAY) and its camera is moved to
a view of the whole hall from its south-west corner once RTAB-Map runs.

Usage: course_sim_check.py [--cases a,b] [--out DIR] [--reference DIR] [--domain 77]
                           [--course hall] [--gui] [--rtabmap-param NAME=VALUE ...]
"""

import argparse
import hashlib
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import time

# DDS isolation before anything ROS is imported: own domain, this machine only,
# no static peers (the laptop normally peers with the real rover), no profile.
_DOMAIN = '77'
for i, a in enumerate(sys.argv):
    if a == '--domain' and i + 1 < len(sys.argv):
        _DOMAIN = sys.argv[i + 1]
os.environ['ROS_DOMAIN_ID'] = _DOMAIN
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_STATIC_PEERS'] = ''
for _k in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_LOCALHOST_ONLY'):
    os.environ.pop(_k, None)
# Gazebo's own transport is not split by ROS domain: a partition of its own
# keeps set_pose and the bridge away from any other simulation on this machine.
os.environ['GZ_PARTITION'] = f'course_sim_check_{_DOMAIN}'
# ... and on the loopback address: over the Wi-Fi address a roam of the
# laptop's Wi-Fi broke Gazebo's service answers ("Host unreachable") mid-run.
os.environ['GZ_IP'] = '127.0.0.1'

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import tf2_ros  # noqa: E402
from ament_index_python.packages import get_package_prefix, get_package_share_directory  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rtabmap_msgs.msg import Info  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Empty  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from visualization_msgs.msg import MarkerArray  # noqa: E402

from course_map.course import load_course  # noqa: E402
from course_map.generate import generate  # noqa: E402
from course_map.geometry import Seg, chain_at, chain_length  # noqa: E402

ROVER_DB = '/workspace/.rtabmap/rover.db'
POS_BUDGET_M = 0.05
YAW_BUDGET_DEG = 3.0
INIT_BUDGET_S = 5.0
CPU_BUDGET_PCT = 1.0
GZ_Z = 0.0385  # base_link height when standing
RTABMAP_OVERRIDES = {}  # --rtabmap-param NAME=VALUE (A/B trials)
GUI = {'on': False, 'log': []}   # --gui: Gazebo with its window
# GUI camera (course frame): above the hall's south-west corner, looking at
# its middle (as the overview picture). x, y, z, pitch.
GUI_VIEW = (-5.6, -3.15, 3.6, 0.55)

# Places of the cases (course places; the start is the course's sim.start).
PLACE_CURVE = 'goal_east'
PLACE_STOP = 'stop_J2'
PLACE_BLIND = 'check_blind'
PLACE_ONE_A = 'check_one_a'
PLACE_ONE_B = 'check_one_b'

REST_S = 10.0
REST_TILT_DEG = 2.0
REST_POS_M = 0.03
REST_YAW_DEG = 1.0
MOVE_M, MOVE_DEG = 0.3, 30.0          # odom_origin: straight ahead, then this much left
ODOM_POS_TOL_M = 0.005
ODOM_ANG_TOL_DEG = 0.2

CAMERA_TOPIC = '/d435i'               # rgbd camera of the sim (depth_camera:=d435i)
PROJ_NEAR_M, PROJ_FAR_M = 0.3, 1.5    # lane_projection: points this far ahead of the camera
PROJ_TOL_PX = 3
PROJ_MIN_RATIO = 0.90
EDGE_MARGIN_PX = 5
OCCLUDED_FACTOR = 0.8                 # depth below this share of the point's distance: hidden
VIS_FAR_M, VIS_BIN_M = 6.0, 0.25      # visibility: distance bins of the start frame
VIS_MIN_POINTS = 5
# base_link before the stop line's middle; far to near, so it reads as an approach
STOP_SERIES_M = (3.2, 2.8, 2.4, 2.0, 1.6, 1.2, 0.8, 0.4)
LINE_GROUPS = {'edge': ('edge', 'edge_dashed', 'corner'), 'centre': ('centre',), 'stop': ('stop',),
               'bay': ('bay',)}
# A pixel has a line's colour by either test:
# - absolute, from the rendered colours in the hall's light (measured on a
#   frame of the camera): floor about (99, 98, 96), white (204, 204, 200),
#   yellow (205, 165, 26), red (183, 39, 35); a pixel half covered by a line
#   still passes;
# - against the floor around it (median over BG_PX): far away the renderer's
#   texture filtering blends a thin line with the floor, which then stands
#   out from its surroundings but no longer reaches the absolute values.
#   The floor's own noise is about 6 grey levels.
COLOUR_TESTS = {
    'white': lambda r, g, b, lo, hi: (lo >= 140) & (hi - lo <= 40),
    'yellow': lambda r, g, b, lo, hi: (r >= 130) & (r - b >= 70) & (g - b >= 50),
    'red': lambda r, g, b, lo, hi: (r >= 120) & (r - g >= 60) & (r - b >= 60),
}
CONTRAST_TESTS = {   # (pixel - surroundings) of: min channel, r - b, g - b, r - g; and the pixel's chroma
    'white': lambda dlo, drb, dgb, drg, chroma: (dlo >= 25) & (chroma <= 45),
    'yellow': lambda dlo, drb, dgb, drg, chroma: (drb >= 40) & (dgb >= 25),
    'red': lambda dlo, drb, dgb, drg, chroma: (drg >= 40) & (drb >= 30),
}
BG_PX = 21

LAP_STEP_M = 0.25
LAP_STEP_DEG = 15.0
LAP_WAIT_S = 1.0       # per step (RTAB-Map updates at 1 Hz)
LC_STEP_DEG = 30.0     # loop_closure fallback: turn in place at start
LC_STEP_WAIT_S = 3.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rpy_deg(q):
    """Roll, pitch, yaw (ZYX) of a quaternion, in degrees."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return [round(math.degrees(a), 4) for a in (roll, pitch, yaw_of(q))]


def pose_of(p, q):
    """Position and orientation as a flat dict (m, deg)."""
    r = rpy_deg(q)
    return {'x': round(p.x, 5), 'y': round(p.y, 5), 'z': round(p.z, 5),
            'roll_deg': r[0], 'pitch_deg': r[1], 'yaw_deg': r[2]}


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def parse_status(text):
    out = {}
    head, _, detail = text.partition(';detail=')
    for kv in head.split(';'):
        k, _, v = kv.partition('=')
        out[k] = v
    out['detail'] = detail
    return out


# ---------------------------------------------------------------------------
# Course <-> Gazebo world, Gazebo calls
# ---------------------------------------------------------------------------

class Frames:
    """Course frame in the Gazebo world (sim.world_pose)."""

    def __init__(self, course):
        wp = course.sim_world_pose
        self.x, self.y, self.yaw = (wp.x, wp.y, wp.yaw) if wp is not None else (0.0, 0.0, 0.0)

    def to_world(self, x, y, yaw=0.0):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y, yaw + self.yaw

    def to_course(self, x, y, yaw=0.0):
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        return c * dx - s * dy, s * dx + c * dy, yaw - self.yaw


def gz_set_pose(x, y, yaw_deg):
    """Rover to a Gazebo world pose, standing."""
    h = math.radians(yaw_deg) / 2
    req = (f'name: "ackermann", position: {{x: {x}, y: {y}, z: {GZ_Z}}}, '
           f'orientation: {{z: {math.sin(h):.9f}, w: {math.cos(h):.9f}}}')
    for _ in range(3):  # Gazebo under load (large map) sometimes answers late
        r = subprocess.run(['timeout', '15', 'gz', 'service', '-s', '/world/warehouse/set_pose',
                            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                            '--req', req], capture_output=True, text=True)
        if 'true' in r.stdout:
            return
    raise RuntimeError(f'set_pose failed: {r.stdout} {r.stderr}')


def set_course_pose(frames, x, y, yaw):
    """Rover to a pose on the course (m, rad)."""
    wx, wy, wyaw = frames.to_world(x, y, yaw)
    gz_set_pose(wx, wy, math.degrees(wyaw))


def gz_true_pose6():
    """Rover pose in the Gazebo world from Gazebo itself: x, y, z, roll, pitch, yaw (m, rad)."""
    for _ in range(3):  # as gz_set_pose: one late answer must not end a session
        r = subprocess.run(['timeout', '10', 'gz', 'model', '-m', 'ackermann', '-p'],
                           capture_output=True, text=True)
        nums = re.findall(r'\[([^\]]+)\]', r.stdout)
        if len(nums) >= 2:
            return [float(v) for v in nums[-2].split()] + [float(v) for v in nums[-1].split()]
    raise RuntimeError(f'gz model: {r.stdout} {r.stderr}')


def gz_true_pose():
    p = gz_true_pose6()
    return p[0], p[1], p[5]


# ---------------------------------------------------------------------------
# ROS side
# ---------------------------------------------------------------------------

class Probe(Node):
    def __init__(self, labels, odom=False, camera=False):
        super().__init__('course_sim_check', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.buf = tf2_ros.Buffer()
        self.tl = tf2_ros.TransformListener(self.buf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status = None
        self.status_log = []           # (wall time, parsed)
        self.first_info_wall = None
        self.info_log = []             # (wall, ref_id, loop_closure_id, proximity_id, landmark_id)
        self.course_tf_wall = []       # wall times of course -> * on /tf
        self.labels = []               # (wall time, bytes)
        self.labels_log = []           # (wall time, bytes, graph nodes, landmark ids)
        self.clock_count = 0
        self.clock_raw = None
        self.odom = {}                 # topic -> [first, last] Odometry
        self.want_after = None         # camera: frames stamped at or after this sim time
        self.frames = {'rgb': {}, 'depth': {}}
        self.camera_info = None
        self.create_subscription(String, '/course_localizer/status', self._on_status, latched)
        self.create_subscription(Info, '/info', self._on_info, 10)
        self.create_subscription(TFMessage, '/tf', self._on_tf, 50)
        self.create_subscription(Clock, '/clock', self._on_clock, 10, raw=True)
        if labels:
            # Only with the course: a /labels subscriber makes RTAB-Map publish it.
            self.create_subscription(MarkerArray, '/labels', self._on_labels, 1, raw=True)
        if odom:
            self.create_subscription(Odometry, '/t265/odom', lambda m: self._on_odom('/t265/odom', m), 50)
        if camera:
            self.create_subscription(Image, f'{CAMERA_TOPIC}/image', lambda r: self._on_frame('rgb', r),
                                     qos_profile_sensor_data, raw=True)
            self.create_subscription(Image, f'{CAMERA_TOPIC}/depth_image', lambda r: self._on_frame('depth', r),
                                     qos_profile_sensor_data, raw=True)
            self.create_subscription(CameraInfo, f'{CAMERA_TOPIC}/camera_info', self._on_camera_info,
                                     qos_profile_sensor_data)

    def _on_status(self, m):
        self.status = parse_status(m.data)
        self.status_log.append((time.time(), self.status))

    def _on_info(self, m):
        if self.first_info_wall is None:
            self.first_info_wall = time.time()
        self.info_log.append((time.time(), m.ref_id, m.loop_closure_id, m.proximity_detection_id, m.landmark_id))

    def _on_odom(self, topic, m):
        self.odom.setdefault(topic, [m, m])[1] = m

    def _on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'course' or t.child_frame_id == 'course':
                self.course_tf_wall.append(time.time())

    def _on_clock(self, raw):
        self.clock_count += 1
        self.clock_raw = raw

    def _on_labels(self, raw):
        self.labels.append((time.time(), len(raw)))
        self.last_labels_raw = raw
        m = deserialize_message(raw, MarkerArray)
        self.labels_log.append((time.time(), len(raw), sum(1 for x in m.markers if x.ns == 'ids'),
                                sorted(-x.id for x in m.markers if x.ns == 'landmarks')))

    def _on_frame(self, kind, raw):
        if self.want_after is None:   # deserialise only when a frame is wanted
            return
        m = deserialize_message(raw, Image)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t >= self.want_after:
            self.frames[kind][t] = m

    def _on_camera_info(self, m):
        self.camera_info = m

    def sim_now(self):
        if self.clock_raw is None:
            return None
        c = deserialize_message(self.clock_raw, Clock).clock
        return c.sec + c.nanosec * 1e-9

    def grab_frame(self, settle_s=1.0, timeout=15.0):
        """RGB and depth image of one stamp, rendered at least settle_s (sim) from now."""
        self.spin_for(settle_s)
        now = self.sim_now()
        self.frames = {'rgb': {}, 'depth': {}}
        self.want_after = (now or 0.0) + 0.2
        try:
            ok = self.spin_for(timeout, until=lambda: set(self.frames['rgb']) & set(self.frames['depth']))
        finally:
            self.want_after = None
        if not ok:
            raise RuntimeError(f'no camera frame on {CAMERA_TOPIC} within {timeout} s')
        t = min(set(self.frames['rgb']) & set(self.frames['depth']))
        return t, self.frames['rgb'][t], self.frames['depth'][t]

    def labels_content(self):
        """(graph nodes, landmarks) in the last /labels message."""
        raw = getattr(self, 'last_labels_raw', None)
        if raw is None:
            return None
        m = deserialize_message(raw, MarkerArray)
        return (sum(1 for x in m.markers if x.ns == 'ids'), sum(1 for x in m.markers if x.ns == 'landmarks'))

    def reset_rtabmap(self):
        cli = self.create_client(Empty, '/rtabmap/reset')
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/rtabmap/reset not available')
        fut = cli.call_async(Empty.Request())
        end = time.time() + 15.0
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_client(cli)
        return fut.done()

    def spin_for(self, seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if until is not None and until():
                return True
        return False

    def initialised(self):
        return bool(self.status) and self.status.get('state') == 'initialised'

    def lookup(self, parent, child):
        try:
            t = self.buf.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_of(t.transform.rotation)

    def lookup_full(self, parent, child):
        try:
            t = self.buf.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:
            return None
        return pose_of(t.transform.translation, t.transform.rotation)

    def lookup_matrix(self, parent, child):
        t = self.buf.lookup_transform(parent, child, rclpy.time.Time())
        tr, q = t.transform.translation, t.transform.rotation
        return quat_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])


def own_gz_processes():
    """Pids started with this check's GZ_PARTITION (other than this script and its parents)."""
    tag = f'GZ_PARTITION={os.environ["GZ_PARTITION"]}'.encode()
    mine, pid = set(), os.getpid()
    while pid > 1:
        mine.add(pid)
        try:
            with open(f'/proc/{pid}/stat') as f:
                pid = int(f.read().rsplit(')', 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
    out = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) in mine:
            continue
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                if tag in f.read().split(b'\0'):
                    out.append(int(pid))
        except OSError:
            continue
    return out


class Sim:
    """robot_bringup headless in its own process group."""

    def __init__(self, out_dir, name, world, extra_args):
        self.localizer_params = os.path.join(out_dir, 'generated', 'course_localizer.yaml')
        self.log_path = os.path.join(out_dir, f'{name}.launch.log')
        db_yaml = os.path.join(out_dir, f'{name}_db.yaml')
        with open(db_yaml, 'w') as f:
            f.write('/**:\n  ros__parameters:\n'
                    f'    database_path: "{os.path.join(out_dir, name + ".db")}"\n')
            # --rtabmap-param: A/B trials only (this file comes after the course's).
            for k, v in RTABMAP_OVERRIDES.items():
                f.write(f'    {k}: "{v}"\n')
        self.cmd = ['ros2', 'launch', 'robot_bringup', 'robot_bringup.launch.py',
                    'depth_camera:=d435i', 'rtabmap:=true', 'localization:=false',
                    'delete_db_on_start:=false', 'nav2:=false', 'rviz:=false',
                    f'gazebo_args:={"" if GUI["on"] else "-s "}-r {world}',
                    f'extra_rtabmap_params_file:={db_yaml}'] + list(extra_args)
        self.proc = None

    def __enter__(self):
        self.log = open(self.log_path, 'w')
        self.log.write(' '.join(shlex.quote(c) for c in self.cmd) + '\n')
        self.log.flush()
        self.proc = subprocess.Popen(self.cmd, stdout=self.log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        return self

    def __exit__(self, *exc):
        if self.proc and self.proc.poll() is None:
            pgid = os.getpgid(self.proc.pid)
            # SIGINT to ros2 launch only: it shuts its processes down in order.
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                pass
            # Whatever is left in the process group (Gazebo children included).
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(pgid, sig)
                except ProcessLookupError:
                    break
                time.sleep(3)
        # Gazebo's server can leave the group (seen with the window on); it
        # still carries this check's own partition, which nothing else uses.
        for sig in (signal.SIGINT, signal.SIGKILL):
            strays = own_gz_processes()
            for pid in strays:
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    pass
            if strays:
                time.sleep(5)
        self.log.close()
        time.sleep(3)

    def log_size(self):
        return os.path.getsize(self.log_path)

    def pid_of(self, exe_suffix):
        for pid in os.listdir('/proc'):
            if not pid.isdigit():
                continue
            try:
                with open(f'/proc/{pid}/cmdline', 'rb') as f:
                    argv0 = f.read().split(b'\0')[0].decode(errors='replace')
                if argv0.endswith(exe_suffix) and os.getpgid(int(pid)) == os.getpgid(self.proc.pid):
                    return int(pid)
            except (OSError, ProcessLookupError):
                continue
        return None


_TWINS = []


def start_twins(params_file):
    exe = os.path.join(get_package_prefix('course_map'), 'lib', 'course_map', 'course_localizer')
    twins = {}
    for name, extra in (('wall', ['-p', 'use_sim_time:=false']),
                        ('idle', ['-p', 'use_sim_time:=true', '-p', 'labels_topic:=/course_check_no_labels'])):
        twins[name] = subprocess.Popen(
            [exe, '--ros-args', '-r', f'__node:=course_localizer_{name}', '--params-file', params_file,
             '-p', f'status_topic:=/course_localizer_{name}/status', '-p', f'course_frame:=course_{name}',
             '-r', '/tf:=/course_check_tf'] + extra,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        _TWINS.append(twins[name])
    return twins


def stop_twins(twins):
    for p in twins.values():
        p.send_signal(signal.SIGINT)
    for p in twins.values():
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()


def cpu_seconds(pid):
    with open(f'/proc/{pid}/stat') as f:
        fields = f.read().rsplit(')', 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')


def pose_check(probe, frames, samples=5):
    """Pose of base_link on the course (TF) against Gazebo's truth."""
    errs = []
    for _ in range(samples):
        probe.spin_for(0.5)
        est = probe.lookup('course', 'ackermann/base_link')
        if est is None:
            return {'ok': False, 'detail': 'no TF course -> ackermann/base_link'}
        tx, ty, tyaw = frames.to_course(*gz_true_pose())
        errs.append((math.hypot(est[0] - tx, est[1] - ty), abs(wrap_deg(math.degrees(est[2] - tyaw)))))
    pos = max(e[0] for e in errs)
    yaw = max(e[1] for e in errs)
    return {'ok': pos <= POS_BUDGET_M and yaw <= YAW_BUDGET_DEG, 'pos_err_m': round(pos, 4),
            'yaw_err_deg': round(yaw, 3)}


def wait_first_update(probe, timeout=300, frames=None, hall=None):
    if not probe.spin_for(timeout, until=lambda: probe.first_info_wall is not None):
        raise RuntimeError('RTAB-Map did not publish /info')
    if GUI['on']:
        gui_view(frames, hall)
    return probe.first_info_wall


def gui_view(frames, hall):
    """Gazebo's window: move its camera to a view of the whole hall (CameraTracking's service)."""
    if frames is None or hall is None:   # world without a course: Gazebo's default view
        return
    cx, cy = (hall.x_min + hall.x_max) / 2.0, (hall.y_min + hall.y_max) / 2.0
    x, y, z, pitch = GUI_VIEW
    wx, wy, wyaw = frames.to_world(x, y, math.atan2(cy - y, cx - x))
    cr, sr, cp, sp = math.cos(wyaw / 2), math.sin(wyaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    q = (-sr * sp, cr * sp, sr * cp, cr * cp)   # yaw about z, then pitch about the new y
    req = (f'pose: {{position: {{x: {wx:.3f}, y: {wy:.3f}, z: {z}}}, orientation: {{x: {q[0]:.6f}, '
           f'y: {q[1]:.6f}, z: {q[2]:.6f}, w: {q[3]:.6f}}}}}')
    r = subprocess.run(['timeout', '15', 'gz', 'service', '-s', '/gui/move_to/pose', '--reqtype', 'gz.msgs.GUICamera',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                       capture_output=True, text=True)
    GUI['log'].append({'t': time.strftime('%H:%M:%S'), 'view_set': 'true' in r.stdout,
                       'reply': (r.stdout + r.stderr).strip()[:200]})


def map_to_odom(probe):
    t = probe.lookup('map', 'odom')
    return None if t is None else {'x': round(t[0], 5), 'y': round(t[1], 5), 'yaw_deg': round(math.degrees(t[2]), 4)}


def subscriptions_of(probe, node):
    try:
        return [(t, ty) for t, ty in probe.get_subscriber_names_and_types_by_node(node, '/')]
    except Exception as e:  # node not found
        return [('error', str(e))]


def closures(probe, since):
    """/info entries from index `since` on with a loop closure or a proximity link."""
    return [e for e in probe.info_log[since:] if e[2] > 0 or e[3] > 0]


def log_problems(path, offset, limit=12):
    """[WARN] and [ERROR] lines of a launch log from byte `offset` on: counts per node, first messages."""
    pat = re.compile(r'^\[([^\]]+)\] \[(WARN|ERROR)\] \[[\d.]+\] \[([^\]]+)\]: (.*)$')
    counts, firsts, seen = {}, [], set()
    with open(path, 'rb') as f:
        f.seek(offset)
        for raw in f.read().decode(errors='replace').splitlines():
            m = pat.match(raw.strip())
            if not m:
                continue
            key = f'{m.group(2)} {m.group(3)}'
            counts[key] = counts.get(key, 0) + 1
            short = re.sub(r'-?\d+(\.\d+)?', '#', m.group(4))[:160]
            if (key, short) not in seen and len(firsts) < limit:
                seen.add((key, short))
                firsts.append(f'{key}: {m.group(4)[:200]}')
    return {'counts': counts, 'first': firsts}


# ---------------------------------------------------------------------------
# Camera: painted lines in the image
# ---------------------------------------------------------------------------

def quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class LinePoints:
    """Painted line points of the lane map in the Gazebo world (floor, z = 0)."""

    def __init__(self, lane_map, frames):
        pts, groups, colours = [], [], []
        group_of = {t: g for g, ts in LINE_GROUPS.items() for t in ts}
        for ln in lane_map['lines']:
            for x, y in ln['points']:
                wx, wy, _ = frames.to_world(x, y)
                pts.append((wx, wy, 0.0))
                groups.append(group_of.get(ln['type'], ln['type']))
                colours.append(ln['colour'])
        self.p = np.array(pts)
        self.group = np.array(groups)
        self.colour = np.array(colours)


def image_array(m, channels):
    dtype = np.uint8 if channels == 3 else np.float32
    a = np.frombuffer(bytes(m.data), dtype=dtype)
    row = m.step // np.dtype(dtype).itemsize
    a = a.reshape(m.height, row)[:, :m.width * channels]
    return a.reshape(m.height, m.width, channels) if channels == 3 else a.reshape(m.height, m.width)


def colour_masks(rgb):
    r, g, b = (rgb[..., i].astype(np.int16) for i in range(3))
    lo, hi = np.minimum(np.minimum(r, g), b), np.maximum(np.maximum(r, g), b)
    bg = cv2.medianBlur(np.ascontiguousarray(rgb), BG_PX).astype(np.int16)
    br, bgg, bb = bg[..., 0], bg[..., 1], bg[..., 2]
    blo = np.minimum(np.minimum(br, bgg), bb)
    k = np.ones((2 * PROJ_TOL_PX + 1, 2 * PROJ_TOL_PX + 1), np.uint8)
    out = {}
    for c, test in COLOUR_TESTS.items():
        m = test(r, g, b, lo, hi) | CONTRAST_TESTS[c](lo - blo, (r - b) - (br - bb), (g - b) - (bgg - bb),
                                                      (r - g) - (br - bgg), hi - lo)
        out[c] = cv2.dilate(m.astype(np.uint8), k) > 0
    return out


class Camera:
    def __init__(self, probe):
        if not probe.spin_for(20.0, until=lambda: probe.camera_info is not None):
            raise RuntimeError(f'no {CAMERA_TOPIC}/camera_info')
        k = probe.camera_info.k
        self.fx, self.cx, self.fy, self.cy = k[0], k[2], k[4], k[5]
        self.w, self.h = probe.camera_info.width, probe.camera_info.height
        # The gz rgbd sensor renders from the d435i_link frame (x ahead, y left, z up).
        if not probe.spin_for(20.0, until=lambda: self._frame(probe) is not None):
            raise RuntimeError('no TF frame d435i_link')
        self.frame = self._frame(probe)
        self.r_bc, self.t_bc = probe.lookup_matrix('ackermann/base_link', self.frame)

    @staticmethod
    def _frame(probe):
        names = [n for n in probe.buf._getFrameStrings() if n.endswith('d435i_link')]
        return names[0] if names else None

    def project(self, lines, pose6, near, far):
        x, y, z, roll, pitch, yaw = pose6
        r_wb = rpy_matrix(roll, pitch, yaw)
        r_wc = r_wb @ self.r_bc
        t_wc = np.array([x, y, z]) + r_wb @ self.t_bc
        pc = (lines.p - t_wc) @ r_wc          # rows: camera-frame coordinates
        fwd, left, up = pc[:, 0], pc[:, 1], pc[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.cx - self.fx * left / fwd
            v = self.cy - self.fy * up / fwd
        m = EDGE_MARGIN_PX
        keep = (fwd >= near) & (fwd <= far) & (u >= m) & (u <= self.w - 1 - m) & (v >= m) & (v <= self.h - 1 - m)
        return np.nonzero(keep)[0], u, v, fwd


def score_frame(cam, lines, pose6, rgb_msg, depth_msg, near, far, groups=None, save=None):
    """Projected line points against the image: per group [points, on line colour], occluded points left out."""
    rgb = image_array(rgb_msg, 3)
    depth = image_array(depth_msg, 1)
    masks = colour_masks(rgb)
    idx, u, v, fwd = cam.project(lines, pose6, near, far)
    if groups is not None:
        idx = idx[np.isin(lines.group[idx], groups)]
    ui, vi = np.rint(u[idx]).astype(int), np.rint(v[idx]).astype(int)
    d = depth[vi, ui]
    # Hidden behind something nearer (a marker, a pillar). Not a few percent:
    # at a grazing angle one pixel row is several percent of the distance.
    occluded = np.isfinite(d) & (d > 0.0) & (d < fwd[idx] * OCCLUDED_FACTOR)
    hit = np.array([bool(masks[c][b, a]) if c in masks else False
                    for c, a, b in zip(lines.colour[idx], ui, vi)], dtype=bool)
    out = {'points': [], 'occluded': int(occluded.sum())}
    keep = ~occluded
    for i, (a, b, ok) in enumerate(zip(ui, vi, hit)):
        if keep[i]:
            out['points'].append((float(fwd[idx[i]]), str(lines.group[idx[i]]), bool(ok)))
    if save:
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
        cv2.imwrite(save[:-4] + '_raw.png', img)
        for i, (a, b, ok) in enumerate(zip(ui, vi, hit)):
            colour = (128, 128, 128) if occluded[i] else ((0, 220, 0) if ok else (0, 0, 255))
            cv2.circle(img, (int(a), int(b)), 1, colour, -1)
        cv2.imwrite(save, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
    return out


def summarise(points):
    n = len(points)
    hits = sum(1 for p in points if p[2])
    by = {}
    for _, g, ok in points:
        a = by.setdefault(g, [0, 0])
        a[0] += 1
        a[1] += int(ok)
    return {'points': n, 'on_line': hits, 'ratio': round(hits / n, 4) if n else None, 'by_type': by}


def farthest(bins, ratio):
    """Upper end of the bins, from the nearest on, whose share of points on the line is >= ratio."""
    out = None
    for b0, b1, n, h in bins:
        if n < VIS_MIN_POINTS:
            continue
        if h / n < ratio:
            break
        out = b1
    return out


# ---------------------------------------------------------------------------
# Session "start": rest, two_markers, odom_origin, lane_projection, visibility
# ---------------------------------------------------------------------------

def odom_pose(m):
    return pose_of(m.pose.pose.position, m.pose.pose.orientation)


def planar_expected(origin, now):
    """`now` with x, y and yaw taken relative to `origin`; z, roll, pitch as they are."""
    yaw0 = math.radians(origin['yaw_deg'])
    dx, dy = now['x'] - origin['x'], now['y'] - origin['y']
    c, s = math.cos(yaw0), math.sin(yaw0)
    return {'x': c * dx + s * dy, 'y': -s * dx + c * dy, 'z': now['z'], 'roll_deg': now['roll_deg'],
            'pitch_deg': now['pitch_deg'], 'yaw_deg': wrap_deg(now['yaw_deg'] - origin['yaw_deg'])}


def pose_diff(a, b):
    return {'pos_m': round(max(abs(a[k] - b[k]) for k in ('x', 'y', 'z')), 5),
            'ang_deg': round(max(abs(wrap_deg(a[k] - b[k])) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')), 4)}


def within(d, pos=ODOM_POS_TOL_M, ang=ODOM_ANG_TOL_DEG):
    return d['pos_m'] <= pos and d['ang_deg'] <= ang


def relay_origin(log_path):
    """x, y, yaw the launched relay latched (from its log line)."""
    for ln in open(log_path, errors='replace'):
        m = re.search(r'Origin latched \(plane only\): x=(-?[\d.]+) y=(-?[\d.]+) yaw=(-?[\d.]+) deg', ln)
        if m:
            return {'x': float(m.group(1)), 'y': float(m.group(2)), 'yaw_deg': float(m.group(3)), 'line': ln.strip()}
    return None


def session_start(out, ctx):
    course, frames, places = ctx['course'], ctx['frames'], ctx['places']
    start = places[course.sim_start]
    res = {}
    with Sim(out, 'start', ctx['shell'], [f'course:={ctx["course_path"]}']) as sim:
        probe = Probe(labels=True, odom=True, camera=True)
        try:
            t0 = wait_first_update(probe, frames=frames, hall=course.hall)
            # rest + two_markers: localiser CPU (twins) over the rest window.
            pid = sim.pid_of('/course_localizer')
            twins = start_twins(sim.localizer_params)
            probe.spin_for(3.0)
            pids = {'launched': pid, 'wall': twins['wall'].pid, 'idle': twins['idle'].pid}
            c0 = {k: cpu_seconds(v) for k, v in pids.items()}
            w0, n0, s0 = time.time(), len(probe.labels), probe.sim_now()
            samples = []
            while time.time() - w0 < REST_S:
                probe.spin_for(0.8)
                samples.append(gz_true_pose6())
            dt = time.time() - w0
            cpu = {k: round(100.0 * (cpu_seconds(v) - c0[k]) / dt, 3) for k, v in pids.items()}
            rtf = round((probe.sim_now() - s0) / dt, 3) if s0 is not None else None
            stop_twins(twins)
            res['rest'] = rest_result(samples, frames, start)
            res['rest']['real_time_factor'] = rtf

            tm = {}
            init = [w for w, s in probe.status_log if s.get('state') == 'initialised']
            tm['init_after_first_update_s'] = round(init[0] - t0, 2) if init else None
            tm['init_ok'] = bool(init) and init[0] - t0 <= INIT_BUDGET_S
            tm['course_tf_before_init'] = len([w for w in probe.course_tf_wall if not init or w < init[0]])
            tm['standing'] = pose_check(probe, frames)
            tm['status_standing'] = probe.status
            tm['cpu_pct_one_core'] = cpu
            win = probe.labels[n0:]
            tm['labels_rate_hz'] = round(len(win) / dt, 2)
            tm['labels_bytes'] = [b for _, b in win][-3:]
            tm['labels_nodes_landmarks'] = probe.labels_content()
            subs = subscriptions_of(probe, 'course_localizer')
            tm['subscribes_image'] = any('Image' in ty[0] or 'image' in t for t, ty in subs if t != 'error')

            # odom_origin at rest: x, y, yaw of the first sample (the spawn pose) taken away.
            od = {'relay_origin': relay_origin(sim.log_path)}
            rest_in = odom_pose(probe.odom['/t265/odom'][1])
            rest_out = probe.lookup_full('odom', 'ackermann/base_link')
            od.update(input_at_rest=rest_in, odom_to_base_at_rest=rest_out,
                      spawn_yaw_world_deg=round(math.degrees(frames.to_world(*start)[2]), 3))
            d = pose_diff(rest_out, dict(rest_in, x=0.0, y=0.0, yaw_deg=0.0)) if rest_out else None
            od['rest_diff_to_planar'] = d
            od['rest_ok'] = bool(d) and within(d) and \
                abs(wrap_deg(rest_in['yaw_deg'] - od['spawn_yaw_world_deg'])) <= 1.0

            # lane_projection at start (straight) and visibility of its frame.
            cam = Camera(probe)
            lp = {'camera': {'frame': cam.frame, 'fx': cam.fx, 'cx': cam.cx, 'fy': cam.fy, 'cy': cam.cy,
                             't_base_cam': [round(v, 4) for v in cam.t_bc]}}
            frame_start = grab_scored(probe, cam, ctx, 'straight_start', PROJ_NEAR_M, VIS_FAR_M)
            lp['straight_start'] = summarise([p for p in frame_start['points'] if p[0] <= PROJ_FAR_M])
            lp['straight_start'].update(frame_start['meta'])
            vis = visibility_table(frame_start['points'])

            # The move: 0.3 m straight ahead, then 30 deg left.
            sx, sy, syaw = start
            set_course_pose(frames, sx + MOVE_M * math.cos(syaw), sy + MOVE_M * math.sin(syaw),
                            syaw + math.radians(MOVE_DEG))
            probe.spin_for(3.0)
            moved_in = odom_pose(probe.odom['/t265/odom'][1])
            moved_out = probe.lookup_full('odom', 'ackermann/base_link')
            origin = od['relay_origin'] or dict(rest_in)
            exp = planar_expected(dict(rest_in, x=origin['x'], y=origin['y'], yaw_deg=origin['yaw_deg']), moved_in)
            od.update(input_after_move=moved_in, output_after_move=moved_out,
                      output_diff=pose_diff(moved_out, exp),
                      output_vs_commanded=pose_diff(moved_out, dict(moved_in, x=MOVE_M, y=0.0, yaw_deg=MOVE_DEG)))
            od['ok'] = od['rest_ok'] and within(od['output_diff']) and within(od['output_vs_commanded'])
            tm['after_move'] = pose_check(probe, frames)
            tm['status_after_move'] = probe.status
            tm['ok'] = bool(tm['init_ok'] and tm['standing']['ok'] and tm['after_move']['ok']
                            and tm['course_tf_before_init'] == 0 and cpu['wall'] < CPU_BUDGET_PCT
                            and not tm['subscribes_image'])
            res['two_markers'], res['odom_origin'] = tm, od

            # lane_projection on the curve and before the stop line.
            for key, place in (('curve_' + PLACE_CURVE, PLACE_CURVE), ('stop_' + PLACE_STOP, PLACE_STOP)):
                set_course_pose(frames, *places[place])
                f = grab_scored(probe, cam, ctx, key, PROJ_NEAR_M, PROJ_FAR_M)
                lp[key] = summarise(f['points'])
                lp[key].update(f['meta'])
            keys = [k for k in lp if k != 'camera']
            lp['ok'] = all(lp[k]['ratio'] is not None and lp[k]['ratio'] >= PROJ_MIN_RATIO
                           and lp[k]['points'] >= 20 for k in keys)
            res['lane_projection'] = lp

            # visibility of the stop line: base_link this far before its middle.
            vis['stop'] = stop_series(probe, cam, ctx)
            res['visibility'] = vis
        finally:
            probe.destroy_node()
    return res


def rest_result(samples, frames, place):
    tilt = max(max(abs(math.degrees(s[3])), abs(math.degrees(s[4]))) for s in samples)
    course_poses = [frames.to_course(s[0], s[1], s[5]) for s in samples]
    pos = max(math.hypot(p[0] - place[0], p[1] - place[1]) for p in course_poses)
    yaw = max(abs(wrap_deg(math.degrees(p[2] - place[2]))) for p in course_poses)
    move = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a in course_poses for b in course_poses)
    return {'samples': len(samples), 'max_tilt_deg': round(tilt, 3), 'pos_from_place_m': round(pos, 4),
            'heading_from_lane_deg': round(yaw, 3), 'moved_during_rest_m': round(move, 4),
            'z_m': round(samples[-1][2], 4),
            'ok': tilt <= REST_TILT_DEG and pos <= REST_POS_M and yaw <= REST_YAW_DEG}


def grab_scored(probe, cam, ctx, name, near, far, groups=None):
    stamp, rgb, depth = probe.grab_frame()
    pose6 = gz_true_pose6()
    path = os.path.join(ctx['frames_dir'], f'{name}.jpg')
    f = score_frame(cam, ctx['lines'], pose6, rgb, depth, near, far, groups, save=path)
    cx, cy, cyaw = ctx['frames'].to_course(pose6[0], pose6[1], pose6[5])
    f['meta'] = {'frame': path, 'stamp': round(stamp, 3), 'occluded': f['occluded'],
                 'true_pose_course': [round(cx, 4), round(cy, 4), round(math.degrees(cyaw), 2)]}
    return f


def visibility_table(points):
    out = {}
    edges = np.arange(PROJ_NEAR_M, VIS_FAR_M + 1e-9, VIS_BIN_M)
    for g in ('edge', 'centre'):
        bins = []
        for b0, b1 in zip(edges[:-1], edges[1:]):
            sel = [p for p in points if p[1] == g and b0 <= p[0] < b1]
            bins.append((round(float(b0), 2), round(float(b1), 2), len(sel), sum(1 for p in sel if p[2])))
        out[g] = {'farthest_m_90pct': farthest(bins, 0.9), 'farthest_m_50pct': farthest(bins, 0.5),
                  'bins': [list(b) for b in bins if b[2]]}
    return out


def stop_series(probe, cam, ctx):
    lm, frames = ctx['lane_map'], ctx['frames']
    lane = places_lane(lm, PLACE_STOP)
    stop = next(s for s in lm['stop_lines'] if s['lane'] == lane)
    segs = piece_segs(lm, lane)
    sx, sy, sh = chain_at(segs, stop['s_lane'])
    rows = []
    for dist in STOP_SERIES_M:
        x, y = sx - dist * math.cos(sh), sy - dist * math.sin(sh)
        set_course_pose(frames, x, y, sh)
        f = grab_scored(probe, cam, ctx, f'stop_{dist:.1f}m', 0.05, 20.0, groups=['stop'])
        s = summarise(f['points'])
        rows.append({'base_to_stop_m': dist, 'camera_to_stop_m': round(dist - cam.t_bc[0], 3),
                     'points': s['points'], 'on_line': s['on_line'], 'ratio': s['ratio']})
    bins = sorted((r['camera_to_stop_m'], r['camera_to_stop_m'], r['points'], r['on_line']) for r in rows)
    return {'stop_line': stop['id'], 'farthest_m_90pct': farthest(bins, 0.9),
            'farthest_m_50pct': farthest(bins, 0.5), 'rows': rows}


# ---------------------------------------------------------------------------
# Session "blind": no_marker, one_then_two
# ---------------------------------------------------------------------------

def session_blind(out, ctx):
    frames, places = ctx['frames'], ctx['places']
    res = {}
    with Sim(out, 'blind', ctx['shell'], [f'course:={ctx["course_path"]}', f'start:={PLACE_BLIND}']):
        probe = Probe(labels=True)
        try:
            t0 = wait_first_update(probe, frames=frames, hall=ctx['course'].hall)
            probe.spin_for(max(0.0, t0 + 20.0 - time.time()))
            states = sorted({s.get('state') for _, s in probe.status_log})
            nm = {'place': PLACE_BLIND, 'true_pose_course': [round(v, 3) for v in frames.to_course(*gz_true_pose())],
                  'states_seen': states, 'status': probe.status, 'course_tf_messages': len(probe.course_tf_wall),
                  'tf_course_map': probe.lookup('course', 'map') is not None}
            nm['ok'] = states == ['not_initialised'] and nm['course_tf_messages'] == 0 and not nm['tf_course_map']
            res['no_marker'] = nm

            ids_a, ids_b = ctx['expect'][PLACE_ONE_A], ctx['expect'][PLACE_ONE_B]
            n_log, n_tf = len(probe.status_log), len(probe.course_tf_wall)
            set_course_pose(frames, *places[PLACE_ONE_A])
            probe.spin_for(12.0)
            r = {'one_marker': {'place': PLACE_ONE_A, 'expected_seen': ids_a,
                                'states_seen': sorted({s.get('state') for _, s in probe.status_log[n_log:]}),
                                'status': probe.status,
                                'course_tf_messages': len(probe.course_tf_wall) - n_tf}}
            t_move = time.time()
            set_course_pose(frames, *places[PLACE_ONE_B])
            probe.spin_for(20.0, until=probe.initialised)
            init = [w for w, s in probe.status_log if s.get('state') == 'initialised']
            r['second_place'] = PLACE_ONE_B
            r['init_after_move_s'] = round(init[0] - t_move, 2) if init else None
            probe.spin_for(2.0)
            r['two_landmarks'] = pose_check(probe, frames) if init else {'ok': False}
            r['status'] = probe.status
            # RTAB-Map reset: the landmarks vanish, only the second marker is seen again.
            n_log = len(probe.status_log)
            r['reset_called'] = probe.reset_rtabmap()
            probe.spin_for(10.0, until=lambda: any(
                s.get('state') == 'not_initialised' for _, s in probe.status_log[n_log:]))
            lost = [w for w, s in probe.status_log[n_log:] if s.get('state') == 'not_initialised']
            probe.spin_for(5.0)
            r['after_reset'] = {
                'not_initialised': bool(lost), 'status': probe.status,
                'course_tf_after_reset': len([w for w in probe.course_tf_wall if lost and w > lost[0] + 0.5])}
        finally:
            probe.destroy_node()
    one, rst = r['one_marker'], r['after_reset']
    used = set((r['status'] or {}).get('ids', '').split(',')) - {''}
    r['ok'] = (one['states_seen'] == ['not_initialised'] and one['course_tf_messages'] == 0
               and (one['status'] or {}).get('seen') == ','.join(str(i) for i in ids_a)
               and r['init_after_move_s'] is not None and r['two_landmarks']['ok']
               and used == {str(i) for i in ids_a + ids_b}
               and rst['not_initialised'] and (rst['status'] or {}).get('state') == 'not_initialised'
               and rst['course_tf_after_reset'] == 0)
    res['one_then_two'] = r
    return res


# ---------------------------------------------------------------------------
# Session "lap": lap, loop_closure
# ---------------------------------------------------------------------------

def places_lane(lane_map, name):
    return next(p for p in lane_map['places'] if p['name'] == name)['lane']


def piece_segs(lane_map, pid):
    p = next(q for q in lane_map['pieces'] if q['id'] == pid)
    return [Seg(d['start'][0], d['start'][1], d['start'][2], d['length'], d.get('curvature', 0.0))
            for d in p['segments']]


def lap_poses(lane_map, start_name):
    """Poses (x, y, yaw) once round from the start place along its lane and the lanes after it."""
    pieces = {p['id']: p for p in lane_map['pieces']}
    sp = next(p for p in lane_map['places'] if p['name'] == start_name)
    chain = [sp['lane']]
    while True:
        cur = pieces[chain[-1]]
        nxt = [s for s in cur['successors'] if pieces[s]['kind'] == 'lane' and pieces[s]['road'] == cur['road']
               and pieces[s]['direction'] == cur['direction']]
        if not nxt:
            raise RuntimeError(f'lane {cur["id"]} does not lead round: the start lane is not on a closed road')
        if nxt[0] == chain[0]:
            break
        chain.append(nxt[0])
    segs = [s for pid in chain for s in piece_segs(lane_map, pid)]
    total = chain_length(segs)
    k_max = max(abs(s.k) for s in segs)
    step = min(LAP_STEP_M, math.radians(LAP_STEP_DEG) / k_max if k_max > 0 else LAP_STEP_M)
    n = int(math.ceil(total / step))
    t0 = sp['s_lane']
    return chain, total, [chain_at(segs, (t0 + total * i / n) % total) for i in range(1, n + 1)]


def session_lap(out, ctx):
    frames = ctx['frames']
    chain, total, poses = lap_poses(ctx['lane_map'], ctx['course'].sim_start)
    res = {}
    with Sim(out, 'lap', ctx['shell'], [f'course:={ctx["course_path"]}']) as sim:
        probe = Probe(labels=True)
        try:
            wait_first_update(probe, frames=frames, hall=ctx['course'].hall)
            if not probe.spin_for(INIT_BUDGET_S + 5, until=probe.initialised):
                return {'lap': {'ok': False, 'detail': 'not initialised at start', 'status': probe.status}}
            probe.spin_for(2.0)
            lap = {'lanes': chain, 'length_m': round(total, 3), 'steps': len(poses),
                   'step_m': round(total / len(poses), 4), 'map_to_odom_before': map_to_odom(probe)}
            n_info, n_status, log0 = len(probe.info_log), len(probe.status_log), sim.log_size()
            rows = []
            w_start, sim_start = time.time(), probe.sim_now()
            prev = None
            for i, (x, y, yaw) in enumerate(poses):
                set_course_pose(frames, x, y, yaw)
                probe.spin_for(LAP_WAIT_S)
                est = probe.lookup('course', 'ackermann/base_link') if probe.initialised() else None
                tx, ty, tyaw = frames.to_course(*gz_true_pose())
                st = probe.status or {}
                # Parts of the error: RTAB-Map's correction (map -> odom; odometry
                # is Gazebo's pose here) and the localiser's fit (course -> map).
                row = {'i': i + 1, 't_s': round(time.time() - w_start, 1), 'x': round(tx, 3), 'y': round(ty, 3),
                       'state': st.get('state'), 'markers_used': st.get('ids'), 'rejected': st.get('rejected'),
                       'fit_rms_m': st.get('rms_m'), 'map_to_odom': map_to_odom(probe),
                       'course_to_map': probe.lookup('course', 'map')}
                if prev is not None:
                    row['step_m'] = round(math.hypot(x - prev[0], y - prev[1]), 4)
                    row['step_deg'] = round(abs(wrap_deg(math.degrees(yaw - prev[2]))), 3)
                prev = (x, y, yaw)
                if est is not None:
                    row['pos_err_m'] = round(math.hypot(est[0] - tx, est[1] - ty), 4)
                    row['yaw_err_deg'] = round(abs(wrap_deg(math.degrees(est[2] - tyaw))), 3)
                rows.append(row)
            probe.spin_for(5.0)
            with open(os.path.join(out, 'lap.json'), 'w') as f:
                json.dump(rows, f, indent=1)
            errs = [r for r in rows if 'pos_err_m' in r]
            pos = sorted(r['pos_err_m'] for r in errs)
            yaws = sorted(r['yaw_err_deg'] for r in errs)
            info = probe.info_log[n_info:]
            lap.update({
                'duration_s': round(time.time() - w_start, 1),
                'real_time_factor': round((probe.sim_now() - sim_start) / (time.time() - w_start), 3),
                'steps_initialised': len(errs),
                'states': sorted({s.get('state') for _, s in probe.status_log[n_status:]}),
                'pos_err_m': {'max': pos[-1], 'p95': pos[int(0.95 * (len(pos) - 1))],
                              'mean': round(sum(pos) / len(pos), 4)} if pos else None,
                'yaw_err_deg': {'max': yaws[-1], 'p95': yaws[int(0.95 * (len(yaws) - 1))],
                                'mean': round(sum(yaws) / len(yaws), 3)} if yaws else None,
                'worst_pos': max(errs, key=lambda r: r['pos_err_m']) if errs else None,
                'worst_yaw': max(errs, key=lambda r: r['yaw_err_deg']) if errs else None,
                'max_step_m': max(r.get('step_m', 0.0) for r in rows),
                'max_step_deg': max(r.get('step_deg', 0.0) for r in rows),
                'rtabmap_updates': len(info),
                'loop_closures': sum(1 for e in info if e[2] > 0),
                'proximity_links': sum(1 for e in info if e[3] > 0),
                'landmark_closures': sum(1 for e in info if e[4] > 0),
                'labels_end': probe.labels_log[-1][1:] if probe.labels_log else None,
                'map_to_odom_after': map_to_odom(probe),
                'log': log_problems(sim.log_path, log0),
            })
            lap['ok'] = bool(pos) and len(errs) == len(rows) and pos[-1] <= POS_BUDGET_M \
                and yaws[-1] <= YAW_BUDGET_DEG
            res['lap'] = lap

            # loop_closure: back at start. Without a closure during the lap,
            # turn in place there until RTAB-Map closes one (at most one turn).
            lc = {'during_lap': len(closures(probe, n_info))}
            yaw = 0.0
            sx, sy, syaw = ctx['places'][ctx['course'].sim_start]
            while not closures(probe, n_info) and yaw < 360.0:
                yaw += LC_STEP_DEG
                set_course_pose(frames, sx, sy, syaw + math.radians(yaw))
                probe.spin_for(LC_STEP_WAIT_S)
            if yaw:
                set_course_pose(frames, sx, sy, syaw)
                probe.spin_for(15.0)
            lc['turned_in_place_deg'] = yaw
            cl = closures(probe, n_info)
            w1 = cl[0][0] if cl else None
            after = probe.status_log[n_status:]
            lc.update({
                'closures': [{'t_s': round(w - w_start, 1), 'ref': ref, 'loop': a, 'proximity': b, 'landmark': c}
                             for w, ref, a, b, c in cl][:10],
                'closure_count': len(cl),
                'states_since_lap_start': sorted({s.get('state') for _, s in after}),
                'first_drop_after_first_closure_s': next(
                    (round(w - w1, 1) for w, s in after if w1 and w >= w1 and s.get('state') != 'initialised'),
                    None),
                'status_end': probe.status,
                'labels_end': probe.labels_log[-1][1:] if probe.labels_log else None,
            })
            lc['pose_end'] = pose_check(probe, frames) if probe.initialised() else {'ok': False}
            expect = set(ctx['expect'][ctx['course'].sim_start])
            lc['ok'] = bool(cl) and lc['states_since_lap_start'] == ['initialised'] and lc['pose_end']['ok'] \
                and bool(lc['labels_end']) and expect <= set(lc['labels_end'][2])
            res['loop_closure'] = lc
        finally:
            probe.destroy_node()
    return res


# ---------------------------------------------------------------------------
# Session "off": off_default
# ---------------------------------------------------------------------------

def normalise_nodes(nodes):
    return sorted(re.sub(r'transform_listener_impl_[0-9a-f]+', 'transform_listener_impl_*', n) for n in nodes)


def rtabmap_params_dump():
    for _ in range(3):
        r = subprocess.run(['ros2', 'param', 'dump', '/rtabmap', '--no-daemon', '--spin-time', '5',
                            '--timeout', '30'], capture_output=True, text=True, timeout=120)
        lines = [ln for ln in r.stdout.splitlines() if 'database_path' not in ln]
        if len(lines) > 10:
            return lines
        time.sleep(3)
    return lines


def session_off(out, ctx, reference):
    with Sim(out, 'off_default', ctx['default_world'], ['x:=0.0', 'y:=0.0']):
        probe = Probe(labels=False, odom=True)
        try:
            wait_first_update(probe)
            probe.spin_for(8.0)
            # Odometry as before the course map: the world pose, passed through.
            odom_rest = {'input_at_rest': odom_pose(probe.odom['/t265/odom'][1]) if '/t265/odom' in probe.odom
                         else None, 'odom_to_base_at_rest': probe.lookup_full('odom', 'ackermann/base_link')}
            nodes = normalise_nodes(
                f'{ns.rstrip("/")}/{n}' for n, ns in probe.get_node_names_and_namespaces()
                if n != 'course_sim_check' and not n.startswith('_ros2cli_'))
            params = rtabmap_params_dump()
        finally:
            probe.destroy_node()
    with open(os.path.join(out, 'off_default_nodes.txt'), 'w') as f:
        f.write('\n'.join(nodes) + '\n')
    with open(os.path.join(out, 'off_default_rtabmap_params.yaml'), 'w') as f:
        f.write('\n'.join(params) + '\n')
    r = {'odom': odom_rest, 'nodes': nodes, 'course_localizer': '/course_localizer' in nodes,
         'marker_detection': next((ln.split(':', 1)[1].strip() for ln in params
                                   if ln.strip().startswith('RGBD/MarkerDetection:')), None)}
    r['ok'] = not r['course_localizer'] and r['marker_detection'] in ("'false'", 'false')
    if reference:
        ref_nodes = normalise_nodes(open(os.path.join(reference, 'nodes.txt')).read().split())
        ref_params = [ln for ln in open(os.path.join(reference, 'rtabmap_params.yaml')).read().splitlines()
                      if 'database_path' not in ln]
        r['nodes_equal_reference'] = nodes == ref_nodes
        r['params_equal_reference'] = params == ref_params
        if not r['nodes_equal_reference']:
            r['nodes_diff'] = {'extra': sorted(set(nodes) - set(ref_nodes)),
                               'missing': sorted(set(ref_nodes) - set(nodes))}
        if not r['params_equal_reference']:
            r['params_diff'] = {'extra': sorted(set(params) - set(ref_params))[:20],
                                'missing': sorted(set(ref_params) - set(params))[:20]}
        r['ok'] = r['ok'] and r['nodes_equal_reference'] and r['params_equal_reference']
    return {'off_default': r}


# ---------------------------------------------------------------------------

def domain_is_free():
    rclpy.init()
    n = Node('course_sim_check_probe')
    end = time.time() + 3.0
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.2)
    # The ros2 command line daemon of this domain does no harm.
    others = [x for x, _ in n.get_node_names_and_namespaces()
              if x != 'course_sim_check_probe' and not x.startswith('_ros2cli_')]
    n.destroy_node()
    rclpy.shutdown()
    return others


SESSIONS = (
    ('start', ('rest', 'two_markers', 'odom_origin', 'lane_projection', 'visibility')),
    ('blind', ('no_marker', 'one_then_two')),
    ('lap', ('lap', 'loop_closure')),
    ('off', ('off_default',)),
)
ALL_CASES = [c for _, cases in SESSIONS for c in cases]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cases', default=','.join(ALL_CASES),
                    help='cases to report; a session runs when one of its cases is asked for')
    ap.add_argument('--out', default='')
    ap.add_argument('--reference', default='', help='dir with nodes.txt and rtabmap_params.yaml of a '
                    'feature-off run before the course map')
    ap.add_argument('--domain', default=_DOMAIN)
    ap.add_argument('--course', default='hall')
    ap.add_argument('--gui', action='store_true', help='Gazebo with its window (on $DISPLAY); default headless')
    ap.add_argument('--rtabmap-param', action='append', default=[], metavar='NAME=VALUE',
                    help='extra RTAB-Map parameter for every case (A/B trials; overrides the course)')
    a = ap.parse_args()
    for kv in a.rtabmap_param:
        k, sep, v = kv.partition('=')
        if not sep or not k:
            ap.error(f'--rtabmap-param {kv!r}: NAME=VALUE expected')
        RTABMAP_OVERRIDES[k] = v
    GUI['on'] = a.gui
    wanted = [c for c in a.cases.split(',') if c]
    unknown = sorted(set(wanted) - set(ALL_CASES))
    if unknown:
        ap.error(f'unknown cases {unknown} (cases: {",".join(ALL_CASES)})')

    out = a.out or tempfile.mkdtemp(prefix='course_sim_check_')
    os.makedirs(out, exist_ok=True)
    busy = domain_is_free()
    if busy:
        print(f'ROS domain {os.environ["ROS_DOMAIN_ID"]} is in use ({busy}); stop that first.', file=sys.stderr)
        return 2

    share = get_package_share_directory('course_map')
    course_path = a.course if os.path.isfile(a.course) else os.path.join(share, 'config', 'courses', a.course + '.yaml')
    course = load_course(course_path)
    if course.hall is None or not course.sim_start:
        print(f'course {course.name}: the check needs a course with sim.hall and sim.start', file=sys.stderr)
        return 2
    default_world = os.path.join(get_package_share_directory('description_robot'), 'worlds', 'warehouse.sdf')
    files = generate(course_path, os.path.join(out, 'generated'), default_world, preview=False)
    with open(files['lane_map']) as f:
        lane_map = json.load(f)
    frames = Frames(course)
    places = {p['name']: (p['x'], p['y'], p['yaw']) for p in lane_map['places']}
    from course_map.geometry import visible_markers
    ctx = {'course': course, 'course_path': course_path, 'frames': frames, 'places': places,
           'lane_map': lane_map, 'shell': default_world, 'default_world': default_world,
           'lines': LinePoints(lane_map, frames), 'frames_dir': os.path.join(out, 'frames'),
           'expect': {n: sorted(i for i, _ in visible_markers(course, *places[n])) for n in places}}
    os.makedirs(ctx['frames_dir'], exist_ok=True)
    db_sha_before = sha256(ROVER_DB) if os.path.exists(ROVER_DB) else None

    runners = {'start': lambda: session_start(out, ctx), 'blind': lambda: session_blind(out, ctx),
               'lap': lambda: session_lap(out, ctx), 'off': lambda: session_off(out, ctx, a.reference)}
    results = {'rtabmap_overrides': dict(RTABMAP_OVERRIDES)} if RTABMAP_OVERRIDES else {}
    timing = {}
    t_all = time.time()
    rclpy.init()
    try:
        for session, cases in SESSIONS:
            if not set(cases) & set(wanted):
                continue
            print(f'--- session {session}: {", ".join(cases)}', flush=True)
            t = time.time()
            try:
                got = runners[session]()
            except Exception as e:  # report and go on with the next session
                got = {c: {'ok': False, 'error': f'{type(e).__name__}: {e}'} for c in cases}
            timing[session] = round(time.time() - t, 1)
            for c in cases:
                if c in wanted:
                    results[c] = got.get(c, {'ok': False, 'error': 'not reached'})
                    print(f'{c}: {json.dumps(results[c], default=str)}', flush=True)
    finally:
        rclpy.shutdown()
        for p in _TWINS:
            if p.poll() is None:
                p.kill()
        # `ros2 param dump` may have started a command line daemon on this domain.
        subprocess.run(['ros2', 'daemon', 'stop'], capture_output=True, timeout=30)
    results['duration_s'] = {'sessions': timing, 'total': round(time.time() - t_all, 1)}
    if GUI['on']:
        x_errors = {}
        for name in os.listdir(out):
            if name.endswith('.launch.log'):
                with open(os.path.join(out, name), errors='replace') as f:
                    bad = [ln.strip()[:200] for ln in f if re.search(
                        r'cannot open display|could not connect to display|X Error|xcb|GLX|qt\.qpa', ln, re.I)]
                x_errors[name] = bad[:5]
        results['gui'] = {'view': GUI['log'], 'x_errors_in_logs': x_errors}
    if db_sha_before:
        results['rover_db_unchanged'] = sha256(ROVER_DB) == db_sha_before
    with open(os.path.join(out, 'results.json'), 'w') as f:
        json.dump(results, f, indent=2, default=str)
    print(f'results: {os.path.join(out, "results.json")}')
    ok = all(v.get('ok', True) for v in results.values() if isinstance(v, dict) and 'ok' in v)
    for name, v in results.items():
        if isinstance(v, dict) and 'ok' in v:
            print(f'{"PASS" if v["ok"] else "FAIL"}  {name}')
    if 'visibility' in results:
        print('visibility (farthest distance ahead of the camera with >= 90 % / >= 50 % of the points found):')
        for g, v in results['visibility'].items():
            print(f'  {g:7s} {v.get("farthest_m_90pct")} m / {v.get("farthest_m_50pct")} m')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
