"""The scenario runner: connect, preconditions, init, arm, the acts, end; always cleans up.

Order of a run (the brief of this package's change):
  connect        Gazebo's true pose feed, the Nav2 action server, the localizer status, PX4's
                 status and failsafe flags (and the subscribers the runner publishes to);
                 anything missing after 20 s of wall time: NOT RUN, naming what is missing.
                 Then the stack's speed and acceleration parameters are read and recorded; a
                 limit that is taken from one that cannot be read gives NOT RUN
  preconditions  upright (roll and pitch at most 5 deg), no goal of someone else running,
                 the session fits the scenario; leftover boxes of an earlier run are removed
  init           base_link within the tolerance of the init position, or driven there first
                 (otherwise: drive; not judged), or NOT RUN (otherwise: fail; never arms)
  boxes          entities with added: init are spawned
  confirmed      the localizer's position confirmed (30 s), unless the first act sets it
  arm            PX4 reports armed within 10 s, else NOT RUN with PX4's answer and the failsafe
                 flags that are set
  acts           each act: its action, its events, until its stop trigger; a goal does not
                 outlive its act
  end            always, whatever happened: cancel a running goal, forced disarm and wait for
                 PX4 to report it, remove every box this run added, upright check, result;
                 after a PX4 watch stopped the run, evidence from PX4 (evidence.py)

The runner stops a run by itself (ABORTED with the reason) when roll or pitch exceeds 15 deg,
base_link is more than 0.30 m from every lane centre while driving to a position, an act's
timeout_s runs out, the pose feed is silent for 2 s of wall time, PX4's status or the action
server disappears, or on SIGINT / SIGTERM. Before the runner has sent its first arm command
nothing can move, and the same stops give NOT RUN. While PX4 reports armed two PX4 watches
stop it too (px4_watch.py): a health failure (vehicle_status.failsafe, a failsafe flag that
keeps PX4 from driving, or a disarm by PX4 itself), and a drive that does not respond (told
to drive at 0.1 m/s or more, the rover still for 2 s of sim time); result.json then has
px4_failure, which run_scenario.sh --all reads.

A box moved by move_entity goes along its path in sim time, one pose every MOVE_PERIOD_S; it
halts while its next pose would bring it within MOVE_HALT_M of the rover's outline and goes
on once it would not (result.json "moves" says when): a model pushed into the rover by pose
commands could throw the rover over. The verdicts see the true clearance from the pose feed.

Sim time comes from Gazebo's pose feed; durations and timeouts are sim seconds. The rover,
the pose feed, the world (boxes) and the lane model are objects with small interfaces
(rover.RosRover, truth.GazeboTruth, truth.GazeboWorld, course_map's LaneModel), so tests
drive the runner with fakes; sleep and monotonic are injectable for the same reason.
"""

import math
import signal
import threading
import time
import traceback
from collections import deque
from datetime import datetime
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from . import judges
from .judges import JudgeInput, Sample
from .px4_watch import DriveWatch, health_failures, set_flags
from .report import stack_text
from .scenario import Act, Action, Entity, ENTITY_PREFIX, Pose, Scenario, trigger_text
from .triggers import STAND_STILL_SPEED_MPS, EventState, Snapshot, StandStillClock, trigger_true

VERDICT_CODES = {'PASS': 0, 'FAIL': 1, 'ABORTED': 2, 'NOT RUN': 3}

SAMPLE_PERIOD_S = 0.05        # 20 Hz of sim time
MOVE_PERIOD_S = 0.05          # a moving box gets a new pose this often (sim s)
MOVE_HALT_M = 0.02            # a moving box halts when its next pose is this near the rover's outline
UPRIGHT_DEG = 5.0             # roll and pitch before and after a run
TILT_ABORT_DEG = 15.0         # roll or pitch that stops a run
LANE_ABORT_M = 0.30           # base_link this far from every lane centre stops a drive
FEED_SILENT_WALL_S = 2.0      # Gazebo's pose feed silent this long (wall): stop
CONNECT_WALL_S = 20.0
CONFIRM_WAIT_S = 30.0
ARM_WAIT_S = 10.0
ARM_RESEND_S = 2.0
DISARM_WAIT_S = 10.0
DISARM_WAIT_WALL_S = 30.0     # the same wait when sim time stands still
DISARM_RESEND_S = 1.0
PX4_SILENT_S = 3.0            # no vehicle_status for this long (sim; PX4 SITL runs in lockstep): gone
SERVER_GONE_S = 2.0           # the action server unavailable this long (sim): gone
GOAL_END_WAIT_S = 5.0         # for a cancelled goal's result
ENTITY_WAIT_WALL_S = 5.0      # for a box to appear in or leave the pose feed
TRUTH_BUFFER_S = 5.0          # true poses kept to compare with the stack's transform
SPEED_WINDOW_S = 0.02         # the true speed at an event: over this much sim time of pose messages
PARAM_WAIT_WALL_S = 5.0       # for the stack's parameter services
ARMED = 2                     # vehicle_status ARMING_STATE_ARMED

# The drive response watch (px4_watch.DriveWatch): told to drive, the rover must move.
DRIVE_MIN_CMD_MPS = 0.1       # |/cmd_vel| that counts as told to drive; RoverManual turns the
#                               motor from its speed dead band (0.05 m/s) on; a larger dead band
#                               read from the stack raises it (RoverManual only)
DRIVE_STILL_MPS = 0.02        # true speed below this is standing (twice the stand-still speed)
DRIVE_STILL_S = 2.0           # sim s told to drive and still; the simulator's drive answers a
#                               command in about 0.25 s (dead time 0.175 s and lag 0.04 s measured in
#                               add-frenet-pursuit-controller), so 2 s never trips on a healthy start
CMD_FRESH_WALL_S = 0.5        # a /cmd_vel older than this (wall; it comes at 20 Hz) is no command

# Stack parameters every result records (node/name), so that runs with other speeds and
# limits can be compared. A scenario's limits may name more; those must be readable.
STACK_PARAMETERS = (
    'controller_server/controller_frequency',
    'controller_server/FollowLane.max_speed_mps',
    'controller_server/FollowLane.min_speed_mps',
    'controller_server/FollowLane.max_accel_mps2',
    'controller_server/FollowLane.max_decel_mps2',
    'controller_server/FollowLane.max_lateral_accel_mps2',
    'controller_server/FollowLane.latency_s',
    'controller_server/FollowLane.speed_latency_s',
    'controller_server/FollowLane.obstacle_stop_margin_m',
    'controller_server/FollowLane.collision_check_length_m',
    'controller_server/FollowLane.lane_borrow',
    'controller_server/FollowLane.borrow_max_speed_mps',
    'controller_server/FollowLane.pass_clearance_m',
    'controller_server/FollowPath.vx_max',
    'controller_server/FollowPath.vx_min',
    'velocity_smoother/smoothing_frequency',
    'velocity_smoother/feedback',
    'velocity_smoother/max_velocity',
    'velocity_smoother/min_velocity',
    'velocity_smoother/max_accel',
    'velocity_smoother/max_decel',
)
# The PX4 drive mode of the session (session.env DRIVE_MODE, start_sim_session.sh --drive-mode):
# the px4_bringup node that runs and its parameters every result records as well. A session.env
# without DRIVE_MODE was written before the option existed, when every session ran RoverManual.
DRIVE_MODE_DEFAULT = 'manual'
DRIVE_MODES = {
    'manual': {'name': 'RoverManual', 'parameters': (
        'rover_manual_mode/max_speed',
        'rover_manual_mode/bidirectional_esc',
        'rover_manual_mode/reversible_esc.min_throttle',
        'rover_manual_mode/reversible_esc.speed_deadband',
    )},
    'speed_rate': {'name': 'Rover Speed Rate', 'parameters': (
        'rover_speed_rate_mode/max_yaw_rate',
        'rover_speed_rate_mode/cmd_vel_timeout',
    )},
}


def drive_mode_of(session: Dict[str, str]) -> str:
    """The session's drive mode (manual for a session.env written before DRIVE_MODE existed)."""
    return session.get('DRIVE_MODE') or DRIVE_MODE_DEFAULT


def stack_parameters(drive_mode: str) -> Tuple[str, ...]:
    """The stack parameters a result records: Nav2's and those of the drive mode that runs (an
    unknown mode adds none; the run still records its name)."""
    return STACK_PARAMETERS + DRIVE_MODES.get(drive_mode, {}).get('parameters', ())


class NotRun(Exception):
    """The scenario could not start; nothing was judged."""


class Aborted(Exception):
    """The runner stopped the run by itself."""


def session_misfits(sc: Scenario, session: Dict[str, str], environ: Dict[str, str]) -> List[str]:
    """What differs between the scenario's needs and the running session (session.env)."""
    out = []
    course = session.get('COURSE_NAME', '')
    if course != sc.course:
        out.append(f'course: the scenario needs {sc.course}, the session runs {course or "none"}')
    lc = session.get('LANE_CONTROLLER', '')
    if sc.session.lane_controller != 'any' and lc != sc.session.lane_controller:
        out.append(f'lane controller: the scenario needs {sc.session.lane_controller}, the session runs {lc or "?"}')
    cm = session.get('COURSE_MARKERS', '')
    if sc.session.course_markers != 'any' and cm != sc.session.course_markers:
        out.append(f'course markers: the scenario needs {sc.session.course_markers}, the session has {cm or "?"}')
    sp = session.get('SPEED_PROFILE', '')
    if sc.session.speed_profile != 'any' and sp != sc.session.speed_profile:
        out.append(f'speed profile: the scenario needs {sc.session.speed_profile}, the session runs {sp or "?"}')
    lb = session.get('LANE_BORROW', '')
    if sc.session.lane_borrow != 'any' and lb != sc.session.lane_borrow:
        out.append(f'lane borrow: the scenario needs {sc.session.lane_borrow}, the session runs {lb or "?"}')
    for env_key, key, what in (('ROS_DOMAIN_ID', 'DOMAIN', 'ROS domain'),
                               ('GZ_PARTITION', 'GZ_PARTITION', 'Gazebo partition')):
        if environ.get(env_key, '') != session.get(key, ''):
            out.append(f'{what}: the runner has {environ.get(env_key, "") or "none"}, '
                       f'the session {session.get(key, "") or "none"}')
    return out


def lane_borrow_misfit(sc: Scenario, params: Dict[str, Any]) -> Optional[str]:
    """The lane controller's own lane_borrow parameter against the scenario's need (session.env
    says what the session was started with; this is what the running stack does). A stack
    without the parameter (built before lane borrowing) keeps to its lane: it fits false."""
    if sc.session.lane_borrow == 'any':
        return None
    v = params.get('controller_server/FollowLane.lane_borrow')
    want = sc.session.lane_borrow == 'true'
    if (v is True) == want:
        return None
    return (f'the lane controller does not do what the scenario needs: controller_server/FollowLane.lane_borrow '
            f'is {"not read" if v is None else v}, the scenario needs lane_borrow {sc.session.lane_borrow}')


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Runner:
    def __init__(self, scenario: Scenario, rover, truth, world, lanes, session: Dict[str, str],
                 environ: Dict[str, str], meta: Optional[Dict[str, Any]] = None,
                 sleep: Callable[[float], None] = time.sleep, monotonic: Callable[[], float] = time.monotonic,
                 poll_s: float = 0.005, log: Callable[[str], None] = print,
                 evidence: Optional[Callable[[str], Dict[str, Any]]] = None):
        self.sc = scenario
        self.rover = rover
        self.truth = truth
        self.world = world
        self.lanes = lanes
        self.session = session
        self.environ = environ
        self.meta = meta or {}
        self._sleep = sleep
        self._mono = monotonic
        self.poll_s = poll_s
        self._print = log
        self.boxes = {e.id: (e.length_m, e.width_m) for e in scenario.entities}
        self.box_at = {e.id: (e.pose.x, e.pose.y, e.pose.yaw) for e in scenario.entities}   # last commanded pose
        self._moves: Dict[str, Dict[str, Any]] = {}   # entity -> its running move_entity

        self.samples: List[Sample] = []
        self.clearances: List[Optional[float]] = []
        self.result: Dict[str, Any] = {}
        self._now = 0.0                      # sim s (Gazebo)
        self._last: Optional[Any] = None     # latest TruthState
        self._truth_buf: Deque[Tuple[float, float, float, float]] = deque()
        self._next_sample_t = -math.inf
        self._act_label = 'connect'
        self._lane_guard = False
        self._guards = False                 # tilt, PX4 and action server stops (after the preconditions)
        self._may_move = False               # an arm command went out: stops are ABORTED, not NOT RUN
        self._arm_tried = False
        self._armed_ok = False               # PX4 reported armed for this run: the PX4 watches apply
        self._evidence = evidence            # collects PX4 evidence when a PX4 watch stops the run
        self._drive = DriveWatch(DRIVE_MIN_CMD_MPS, DRIVE_STILL_MPS, DRIVE_STILL_S, CMD_FRESH_WALL_S)
        self._px4_count = -1
        self._px4_seen_t = 0.0
        self._server_check_wall = -math.inf
        self._server_gone_t: Optional[float] = None
        self._signal: Optional[str] = None
        self._locate_cache: Optional[Tuple[float, float, float, Any]] = None
        self.added: Dict[str, Entity] = {}   # boxes this run asked Gazebo for (removed at the end)
        self.params: Dict[str, Any] = {}     # stack parameters, 'node/name' -> value (None: not read)
        self.drive_mode = drive_mode_of(session)

    # -- logging and stops -------------------------------------------------

    def log(self, msg: str):
        self._print(f'[{datetime.now().strftime("%H:%M:%S")}] {msg}')

    def _stop(self, why: str):
        raise (Aborted if self._may_move else NotRun)(why)

    def _fail(self, before_story: bool, why: str):
        if before_story:
            raise NotRun(why)
        self._stop(why)

    def _has_model(self, name: str) -> bool:
        st = self.truth.latest()
        return st is not None and name in st.names

    def _model_gone(self, name: str) -> bool:
        st = self.truth.latest()
        return st is not None and self._mono() - st.wall_t <= FEED_SILENT_WALL_S and name not in st.names

    def _on_signal(self, signum, _frame):
        self._signal = signal.Signals(signum).name

    def request_stop(self, why: str):
        """Stop the run from another thread (as a signal does)."""
        self._signal = why

    # -- time, samples, guards ---------------------------------------------

    def _tick(self, check: bool = True):
        """Wait one poll, read the pose feed, take a sample when one is due, check the guards."""
        self._sleep(self.poll_s)
        if check and self._signal:
            self._stop(f'{self._signal} received')
        st = self.truth.latest()
        if st is None or self._mono() - st.wall_t > FEED_SILENT_WALL_S:
            if check:
                self._stop("Gazebo's pose feed is silent (2 s of wall time without a pose)")
            return st
        if self._last is None or st.sim_t != self._last.sim_t:
            self._truth_buf.append((st.sim_t, st.x, st.y, st.yaw))
            while self._truth_buf and self._truth_buf[0][0] < st.sim_t - TRUTH_BUFFER_S:
                self._truth_buf.popleft()
        self._last = st
        self._now = st.sim_t
        px4 = self.rover.px4()
        if px4 is not None and px4.count != self._px4_count:
            self._px4_count, self._px4_seen_t = px4.count, st.sim_t
        if self._mono() - self._server_check_wall >= 0.5:
            self._server_check_wall = self._mono()
            if self.rover.server_ready():
                self._server_gone_t = None
            elif self._server_gone_t is None:
                self._server_gone_t = st.sim_t
        if check and self._guards:
            tilt = math.degrees(max(abs(st.roll), abs(st.pitch)))
            if tilt > TILT_ABORT_DEG:
                self._stop(f'tilted {tilt:.1f} deg (roll {math.degrees(st.roll):.1f}, pitch '
                           f'{math.degrees(st.pitch):.1f}; limit {TILT_ABORT_DEG:g})')
            if st.sim_t - self._px4_seen_t > PX4_SILENT_S:
                self._stop(f'PX4 status disappeared (no vehicle_status for {PX4_SILENT_S:g} s)')
            if self._server_gone_t is not None and st.sim_t - self._server_gone_t > SERVER_GONE_S:
                self._stop('the Nav2 action server navigate_to_pose disappeared')
            if self._armed_ok:
                self._check_px4_health(px4)
        if self._moves:
            self._step_moves(st)
        # One sample per pose message: a tick that sees the same message again takes none (it
        # would repeat the time stamp with speed 0).
        if st.sim_t >= self._next_sample_t and (not self.samples or st.sim_t > self.samples[-1].t):
            self._take_sample(st, check)
        return st

    def _take_sample(self, st, check: bool):
        prev = self.samples[-1] if self.samples else None
        speed = step = forward = 0.0
        if prev is not None and st.sim_t > prev.t:
            dx, dy = st.x - prev.x, st.y - prev.y
            dist = math.hypot(dx, dy)
            speed = dist / (st.sim_t - prev.t)
            if speed >= STAND_STILL_SPEED_MPS:   # standing jitter is not path
                step = dist
                forward = dx * math.cos(prev.yaw) + dy * math.sin(prev.yaw)
        loc = self._locate(st.x, st.y, st.yaw)
        lz = self.rover.localizer()
        g = self.rover.goal()
        est_along = est_across = None
        e = self.rover.estimate()
        if e is not None:
            tr = self._truth_at(e[3])
            if tr is not None:
                ex, ey = e[0] - tr[0], e[1] - tr[1]
                c, s = math.cos(tr[2]), math.sin(tr[2])
                est_along, est_across = c * ex + s * ey, -s * ex + c * ey
        ents = {k: v for k, v in st.entities.items() if k in self.boxes}
        smp = Sample(t=st.sim_t, x=st.x, y=st.y, yaw=st.yaw, roll=st.roll, pitch=st.pitch, speed=speed,
                     step=step, forward=forward, act=self._act_label,
                     piece=loc['piece'] if loc else None, section=loc['section'] if loc else None,
                     offset=loc['offset'] if loc else None, state=lz.position if lz else None,
                     est_along=est_along, est_across=est_across, goal=g.status if g else None,
                     recoveries=g.recoveries if g else None, entities=ents)
        self.samples.append(smp)
        c = judges.clearance(smp, self.boxes) if ents else None
        self.clearances.append(None if c is None else c[0])
        # The next multiple of the period after this sample; the 1e-6 keeps a time stamp that is a
        # multiple (138.35 / 0.05 = 2766.9999999999995) from being given as its own next time.
        self._next_sample_t = (math.floor(st.sim_t / SAMPLE_PERIOD_S + 1e-6) + 1) * SAMPLE_PERIOD_S
        if check and self._guards and self._armed_ok:
            cmd = self.rover.command()
            reason = self._drive.update(st.sim_t, speed, cmd.linear_x if cmd else None,
                                        self._mono() - cmd.wall_t if cmd else None)
            if reason:
                self.result['px4_failure'] = {'kind': 'drive', 'reason': reason, 'act': self._act_label,
                                              't': st.sim_t, 'commanded_mps': round(self._drive.cmd_min, 3),
                                              'still_s': self._drive.still_s}
                self._stop(reason)
        if check and self._lane_guard and (loc is None or loc['distance'] > LANE_ABORT_M):
            near = self.lanes.locate(st.x, st.y)
            if near is None or near['distance'] > LANE_ABORT_M:
                self._stop(f'base_link left the lanes: {near["distance"] if near else math.inf:.2f} m from the '
                           f'nearest lane centre at ({st.x:.2f}, {st.y:.2f}) (limit {LANE_ABORT_M:g} m)')

    def _check_px4_health(self, px4):
        """While armed: a failure that keeps PX4 from driving ends the run (ABORTED)."""
        if px4 is None:
            return
        flags = self.rover.px4_flags()
        failures = health_failures(px4.failsafe, flags.flags if flags else None)
        if px4.arming_state != ARMED:
            failures.insert(0, 'disarmed by PX4')
        if failures:
            self.result['px4_failure'] = {'kind': 'health', 'flags': failures, 'act': self._act_label,
                                          't': self._now, 'arming_state': px4.arming_state,
                                          'nav_state': px4.nav_state}
            self._stop(f'PX4 health failure while armed: {", ".join(failures)}')

    def _locate(self, x, y, yaw):
        c = self._locate_cache
        if c is not None and abs(c[0] - x) < 1e-3 and abs(c[1] - y) < 1e-3 and abs(_wrap(c[2] - yaw)) < 1e-3:
            return c[3]
        loc = self.lanes.locate(x, y, yaw)
        self._locate_cache = (x, y, yaw, loc)
        return loc

    def _truth_at(self, t: float) -> Optional[Tuple[float, float, float]]:
        buf = self._truth_buf
        if not buf or t < buf[0][0] - 1e-6 or t > buf[-1][0] + 0.2:
            return None
        if t >= buf[-1][0]:
            return buf[-1][1:]
        prev = buf[0]
        for cur in buf:
            if cur[0] >= t:
                if cur[0] == prev[0]:
                    return cur[1:]
                f = (t - prev[0]) / (cur[0] - prev[0])
                return (prev[1] + f * (cur[1] - prev[1]), prev[2] + f * (cur[2] - prev[2]),
                        _wrap(prev[3] + f * _wrap(cur[3] - prev[3])))
            prev = cur
        return buf[-1][1:]

    def _speed_now(self) -> Optional[float]:
        """base_link's true speed over the last SPEED_WINDOW_S of sim time (pose messages; the
        samples are 0.05 s apart, too coarse while the speed changes)."""
        buf = self._truth_buf
        if len(buf) < 2:
            return None
        t1, x1, y1, _ = buf[-1]
        for t0, x0, y0, _ in reversed(buf):
            if t1 - t0 >= SPEED_WINDOW_S - 1e-9:
                return math.hypot(x1 - x0, y1 - y0) / (t1 - t0)
        t0, x0, y0, _ = buf[0]
        return math.hypot(x1 - x0, y1 - y0) / (t1 - t0) if t1 > t0 else None

    def _wait(self, what: str, sim_s: float, done: Callable[[], bool], check: bool = True,
              wall_s: Optional[float] = None) -> bool:
        """Tick until done() or sim_s of sim time (or wall_s of wall time) have passed."""
        t0, w0 = self._now, self._mono()
        while True:
            self._tick(check)
            if done():
                return True
            if self._now - t0 > sim_s or (wall_s is not None and self._mono() - w0 > wall_s):
                return False

    # -- the run -----------------------------------------------------------

    def run(self) -> Dict[str, Any]:
        sc = self.sc
        self.result = {
            'scenario': sc.name, 'file': sc.path, 'description': sc.description, 'course': sc.course,
            'verdict': None, 'reason': '', 'started': datetime.now().astimezone().isoformat(timespec='seconds'),
            'drive_mode': self.drive_mode,
            'drive_mode_name': DRIVE_MODES.get(self.drive_mode, {}).get('name', self.drive_mode),
            **self.meta, 'session': dict(self.session), 'acts': [], 'story': {}, 'end': {},
        }
        old = {}
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM):
                old[sig] = signal.signal(sig, self._on_signal)
        self._print(f'START scenario {sc.name} {datetime.now().strftime("%Y-%m-%d %H:%M:%S")} '
                    f'(drive mode {self.result["drive_mode_name"]}, {self.drive_mode})')
        verdict, reason = 'NOT RUN', ''
        try:
            self._connect()
            self._preconditions()
            self._init()
            self._spawn_initial_boxes()
            first = sc.story[0].action.kind
            if first != 'set_position':
                self._wait_confirmed('before the story')
            self._arm()
            self._story()
            failed = [v for a in self.result['acts'] for v in a.get('verdicts', []) if v['result'] != 'PASS']
            failed += [v for v in self.result['story'].get('verdicts', []) if v['result'] != 'PASS']
            verdict = 'FAIL' if failed else 'PASS'
            if failed:
                reason = 'failed: ' + ', '.join(v['key'] for v in failed)
        except NotRun as e:
            verdict, reason = 'NOT RUN', str(e)
        except Aborted as e:
            verdict, reason = 'ABORTED', str(e)
        except Exception as e:   # noqa: BLE001 - a bug must still end in a stopped, disarmed rover
            verdict = 'ABORTED' if self._may_move else 'NOT RUN'
            reason = f'internal error: {e!r}'
            self.result['traceback'] = traceback.format_exc()
        if verdict in ('ABORTED', 'NOT RUN'):
            self.log(f'{verdict}: {reason}')
        problems = self._end()
        if problems:
            if verdict in ('PASS', 'FAIL'):
                verdict = 'ABORTED'
                reason = 'the end did not complete: ' + '; '.join(problems)
            else:
                reason += ' (and at the end: ' + '; '.join(problems) + ')'
        for sig, h in old.items():
            signal.signal(sig, h)
        self.result.update(verdict=verdict, reason=reason, exit_code=VERDICT_CODES[verdict],
                           ended=datetime.now().astimezone().isoformat(timespec='seconds'))
        return self.result

    # -- connect and preconditions -----------------------------------------

    def _connect(self):
        self._act_label = 'connect'
        w0 = self._mono()
        need_pose = self.sc.uses_set_position
        while True:
            self._sleep(0.1)
            if self._signal:
                raise NotRun(f'{self._signal} received while connecting')
            missing = []
            st = self.truth.latest()
            if st is None or self._mono() - st.wall_t > FEED_SILENT_WALL_S:
                missing.append(f"Gazebo's pose feed of the rover (world {self.session.get('WORLD', '?')}, "
                               'model ackermann; the runner works in the simulator only)')
            missing += self.rover.missing(need_pose)
            if not missing:
                break
            if self._mono() - w0 > CONNECT_WALL_S:
                raise NotRun(f'missing after {CONNECT_WALL_S:g} s: ' + '; '.join(missing))
        self._now = st.sim_t
        self._px4_seen_t = st.sim_t
        self.log('connected: pose feed, Nav2, localizer, PX4')
        self._read_parameters()

    def _read_parameters(self):
        """Read and record the stack's parameters; the ones the scenario's limits use must be there."""
        need = self.sc.parameters
        keys = list(dict.fromkeys(list(stack_parameters(self.drive_mode)) + [p.key for p in need]))
        values = self.rover.parameters(keys, PARAM_WAIT_WALL_S)
        self.params = {k: values.get(k) for k in keys}
        nested: Dict[str, Dict[str, Any]] = {}
        for k, v in self.params.items():
            node, name = k.rsplit('/', 1)
            nested.setdefault(node, {})[name] = v
        self.result['stack_parameters'] = nested
        # RoverManual stops every command below its speed dead band: a smaller command is no
        # command to drive. Rover Speed Rate has no dead band (PX4's speed loop drives any speed).
        if self.drive_mode == 'manual':
            deadband = self.params.get('rover_manual_mode/reversible_esc.speed_deadband')
            if self.params.get('rover_manual_mode/bidirectional_esc') and isinstance(deadband, (int, float)):
                self._drive.min_cmd_mps = max(DRIVE_MIN_CMD_MPS, float(deadband))
        self.result['drive_watch'] = {'min_cmd_mps': self._drive.min_cmd_mps, 'still_mps': self._drive.still_mps,
                                      'still_s': self._drive.still_s, 'fresh_wall_s': self._drive.fresh_wall_s}
        missing = [p.text() for p in need if judges.resolve_limit(p, self.params)[0] is None]
        if missing:
            raise NotRun("the scenario's limits need stack parameters that could not be read: " + ', '.join(missing))
        self.log(f'stack: {stack_text(self.params, self.drive_mode)}')

    def _preconditions(self):
        self._act_label = 'preconditions'
        st = self._tick()
        tilt = math.degrees(max(abs(st.roll), abs(st.pitch)))
        self.result['upright_before'] = {'roll_deg': math.degrees(st.roll), 'pitch_deg': math.degrees(st.pitch)}
        if tilt > UPRIGHT_DEG:
            raise NotRun(f'not upright: roll {math.degrees(st.roll):.1f} deg, pitch {math.degrees(st.pitch):.1f} deg '
                         f'(at most {UPRIGHT_DEG:g})')
        if self.rover.other_goal_running():
            raise NotRun('a NavigateToPose goal of someone else is running: cancel it first')
        misfit = session_misfits(self.sc, self.session, self.environ)
        if misfit:
            raise NotRun('the session does not fit the scenario: ' + '; '.join(misfit))
        stack_misfit = lane_borrow_misfit(self.sc, self.params)
        if stack_misfit:
            raise NotRun(stack_misfit)
        for name in sorted(n for n in st.names if n.startswith(ENTITY_PREFIX)):
            self.log(f'removing {name}, left in Gazebo by an earlier run')
            try:
                self.world.remove(name)
            except Exception as e:   # noqa: BLE001
                raise NotRun(f'could not remove {name}, left by an earlier run: {e}')
            if not self._wait(f'{name} to go', 1e9, lambda n=name: self._model_gone(n), wall_s=ENTITY_WAIT_WALL_S):
                raise NotRun(f'{name}, left by an earlier run, is still in Gazebo')
        self._guards = True

    # -- init ----------------------------------------------------------------

    def _init_offset(self) -> Tuple[float, float, float]:
        p = self.sc.init.position.pose
        st = self._last
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        dx, dy = st.x - p.x, st.y - p.y
        return c * dx + s * dy, -s * dx + c * dy, _wrap(st.yaw - p.yaw)

    def _within_init(self) -> Tuple[bool, str]:
        ini = self.sc.init
        along, across, dyaw = self._init_offset()
        ok = abs(along) <= ini.along_m and abs(across) <= ini.across_m and abs(math.degrees(dyaw)) <= ini.yaw_deg
        text = (f'along {along:+.3f} m, across {across:+.3f} m, yaw {math.degrees(dyaw):+.1f} deg '
                f'(tolerance {ini.along_m:g} m, {ini.across_m:g} m, {ini.yaw_deg:g} deg)')
        return ok, text

    def _init(self):
        self._act_label = 'init'
        ini = self.sc.init
        self._tick()
        ok, text = self._within_init()
        st = self._last
        here = Pose(st.x, st.y, st.yaw).text()
        rec = {'position': ini.position.label, 'pose_before': [st.x, st.y, math.degrees(st.yaw)],
               'offset_before': text, 'drove': False}
        self.result['init'] = rec
        if ok:
            self.log(f'init: base_link at {here} is at {ini.position.label}: {text}')
            return
        if ini.otherwise == 'fail':
            raise NotRun(f'init: base_link stands at {here}, not at {ini.position.label}: {text}')
        self.log(f'init: base_link at {here}, not at {ini.position.label} ({text}): driving there first')
        self._wait_confirmed('to drive to the init position')
        self._arm()
        rec['drove'] = True
        self._lane_guard = True
        p = ini.position.pose
        self.rover.clear_goal()
        self.rover.send_goal(p.x, p.y, p.yaw)
        still = StandStillClock(self._now)
        n = len(self.samples)
        t0 = self._now

        def arrived():
            nonlocal n
            for s in self.samples[n:]:
                still.update(s.t, s.speed)
            n = len(self.samples)
            g = self.rover.goal()
            return g is not None and g.done and self._now - still.since >= 1.0

        reached = self._wait('the init position', ini.timeout_s, arrived)
        self._lane_guard = False
        g = self.rover.goal()
        rec['drive'] = {'goal': g.as_dict() if g else None, 'duration_s': self._now - t0}
        if not reached:
            self._end_goal()
            raise NotRun(f'init: the drive to {ini.position.label} did not end within {ini.timeout_s:g} s')
        ok, text = self._within_init()
        rec['offset_after'] = text
        if not ok:
            raise NotRun(f'init: the drive to {ini.position.label} ended {g.status if g else "?"} outside the '
                         f'tolerance: {text}')
        self.log(f'init: reached {ini.position.label}: {text}')

    def _spawn_initial_boxes(self):
        self._act_label = 'init'
        for e in self.sc.entities:
            if e.added == 'init':
                self._add_box(e, before_story=True)

    # -- localizer, arming -----------------------------------------------------

    def _wait_confirmed(self, why: str):
        lz = self.rover.localizer()
        if lz is not None and lz.position == 'confirmed':
            return
        self.log(f'waiting for the course position to be confirmed ({why}) ...')

        def confirmed():
            z = self.rover.localizer()
            return z is not None and z.position == 'confirmed'

        if not self._wait('confirmed', CONFIRM_WAIT_S, confirmed):
            z = self.rover.localizer()
            raise NotRun(f'the course position is not confirmed after {CONFIRM_WAIT_S:g} s '
                         f'(position {z.position if z else "?"}, source {z.source if z else "?"})')

    def _armed(self) -> bool:
        p = self.rover.px4()
        return p is not None and p.arming_state == 2

    def _arm(self):
        self._may_move = True
        if self._armed():
            self.result.setdefault('arm', {'already_armed': True})
            self._armed_ok = True
            return
        self._arm_tried = True
        w0, t0 = self._mono(), self._now
        sends = 0
        last = -math.inf
        while True:
            if self._now - last >= ARM_RESEND_S:
                self.rover.send_arm()
                sends += 1
                last = self._now
            self._tick()
            if self._armed():
                self._armed_ok = True
                self.result['arm'] = {'armed_after_s': self._now - t0, 'commands': sends,
                                      'answers': self.rover.arm_answers(w0)}
                self.log(f'armed after {self._now - t0:.1f} s ({sends} command{"s" if sends > 1 else ""})')
                return
            if self._now - t0 > ARM_WAIT_S:
                p = self.rover.px4()
                answers = self.rover.arm_answers(w0)
                state = (f'arming state {p.arming_state}, nav state {p.nav_state}, pre-flight checks '
                         f'{"pass" if p.pre_flight_checks_pass else "fail"}') if p else 'no status'
                flags = self.rover.px4_flags()
                named, always = set_flags(flags.flags if flags else None)
                why = (f'failsafe flags set: {", ".join(named)}' if named else
                       'no failsafe flag set beyond those always set in the simulator (the reason is in '
                       "PX4's health report on its console)")
                self.result['arm'] = {'armed_after_s': None, 'commands': sends, 'answers': answers,
                                      'flags_set': named, 'flags_always_set_in_sim': always}
                self.result['px4_failure'] = {'kind': 'arming', 'flags': named, 'act': self._act_label}
                raise NotRun(f'PX4 did not arm within {ARM_WAIT_S:g} s: PX4 answered '
                             f'{", ".join(answers) or "nothing"} ({state}; {why})')

    # -- the story -----------------------------------------------------------

    def _story(self):
        sc = self.sc
        t0, w0 = self._now, self._mono()
        for act in sc.story:
            self._run_act(act)
        t1 = self._now
        acts = [a.name for a in sc.story]
        samples = [s for s in self.samples if s.act in acts]
        fired = [e for a in self.result['acts'] for e in a['events'] if e['fired_t'] is not None]
        inp = JudgeInput(samples=samples, t0=t0, t1=t1, events={e['event']: e['fired_t'] for e in fired},
                         boxes=self.boxes, event_speeds={e['event']: e['speed_mps'] for e in fired
                                                         if e['speed_mps'] is not None},
                         params=self.params)
        self.result['story'] = {'duration_s': t1 - t0, 'real_time_factor': self._rtf(t0, w0),
                                'verdicts': [v.as_dict() for v in judges.judge(sc.expect, inp)],
                                'report': judges.report(inp)}

    def _run_act(self, act: Act):
        a = act.action
        rec: Dict[str, Any] = {'act': act.name, 'action': a.text(), 'start_t': self._now, 'end_t': None,
                               'duration_s': None, 'real_time_factor': None,
                               'stop_trigger': trigger_text(act.stop_trigger),
                               'timeout_s': act.timeout_s, 'ended_by': 'aborted', 'goal': None,
                               'events': [{'event': e.name, 'action': e.action.text(), 'fired_t': None,
                                           'speed_mps': None} for e in act.events], 'verdicts': []}
        self.result['acts'].append(rec)
        self._act_label = act.name
        self.log(f'act {act.name}: {a.text()}')
        t0, w0 = self._now, self._mono()
        self.rover.clear_goal()
        has_goal = a.kind == 'acquire_position'
        self._lane_guard = has_goal
        try:
            # A sample where the act starts (moved_m and the event measures count from it).
            self._next_sample_t = -math.inf
            self._tick()
            if has_goal:
                p = a.position.pose
                self.rover.send_goal(p.x, p.y, p.yaw)
            else:
                self._do(a)
            events = [EventState(e) for e in act.events]
            still = StandStillClock(t0)
            travelled = 0.0
            n = len(self.samples)
            while True:
                self._tick()
                if len(self.samples) == n:
                    continue
                for s in self.samples[n:]:
                    travelled += s.step
                    still_s = still.update(s.t, s.speed)
                n = len(self.samples)
                g = self.rover.goal() if has_goal else None
                lz = self.rover.localizer()
                snap = Snapshot(elapsed_s=self._now - t0, traveled_m=travelled, still_s=still_s,
                                goal=g.status if g is not None and g.done else None,
                                position_state=lz.position if lz else None)
                for i, ev in enumerate(events):
                    if ev.check(self._now, snap):
                        speed = self._speed_now()
                        rec['events'][i].update(fired_t=self._now, speed_mps=speed)
                        self.log(f'  event {ev.event.name}: {ev.event.action.text()} (true speed '
                                 f'{"?" if speed is None else f"{speed:.2f}"} m/s)')
                        self._do(ev.event.action)
                if trigger_true(act.stop_trigger, snap):
                    rec['ended_by'] = 'stop trigger'
                    break
                if act.timeout_s is not None and self._now - t0 > act.timeout_s:
                    rec['ended_by'] = 'aborted: timeout'
                    self._stop(f'act {act.name}: timeout_s {act.timeout_s:g} ran out '
                               f'(stop trigger {trigger_text(act.stop_trigger)} did not hold)')
        finally:
            self._lane_guard = False
            rec['end_t'] = self._now
            rec['duration_s'] = self._now - t0
            rec['real_time_factor'] = self._rtf(t0, w0)
            if has_goal:
                g = self.rover.goal()
                rec['goal'] = g.as_dict() if g else None
                if g is not None and g.result_wall is not None:
                    rec['goal']['result_after_wall_s'] = g.result_wall - g.sent_wall
        # A goal does not outlive its act (an act's end stops its actions).
        if has_goal:
            self._end_goal()
            g = self.rover.goal()
            if g is not None and rec['goal'] is not None and rec['goal']['status'] != g.status:
                rec['goal']['after_act_end'] = g.status
        acts_samples = [s for s in self.samples if s.act == act.name]
        fired = [e for e in rec['events'] if e['fired_t'] is not None]
        inp = JudgeInput(samples=acts_samples, t0=t0, t1=rec['end_t'], target=a.position.pose if has_goal else None,
                         goal=rec['goal'], events={e['event']: e['fired_t'] for e in fired}, boxes=self.boxes,
                         event_speeds={e['event']: e['speed_mps'] for e in fired if e['speed_mps'] is not None},
                         params=self.params)
        rec['verdicts'] = [v.as_dict() for v in judges.judge(act.expect, inp)]
        rec['report'] = judges.report(inp)
        status = rec['goal']['status'] if rec['goal'] else ''
        self.log(f'act {act.name} ended after {rec["duration_s"]:.1f} s{": goal " + status if status else ""}')

    def _rtf(self, t0: float, w0: float) -> Optional[float]:
        """Sim seconds per wall second since (t0, w0): Nav2's loops run on wall time, so their
        delays in sim time scale with it."""
        w = self._mono() - w0
        return (self._now - t0) / w if w > 0.0 else None

    def _end_goal(self, check: bool = True):
        g = self.rover.goal()
        if g is None or g.done:
            return
        self.rover.cancel_goal()
        self._wait('the goal to end', GOAL_END_WAIT_S, lambda: (self.rover.goal() or g).done, check=check,
                   wall_s=2 * GOAL_END_WAIT_S + 5)

    def _do(self, a: Action):
        """An act's or event's action, other than a goal or a wait."""
        if a.kind == 'cancel_goal':
            self.rover.cancel_goal()
        elif a.kind == 'set_position':
            p = a.position.pose
            along, across, eyaw = a.error
            c, s = math.cos(p.yaw), math.sin(p.yaw)
            x, y, yaw = p.x + c * along - s * across, p.y + s * along + c * across, _wrap(p.yaw + eyaw)
            n = self.rover.set_position(x, y, yaw, a.sigma_xy_m,
                                        None if a.sigma_yaw_deg is None else math.radians(a.sigma_yaw_deg))
            if n == 0:
                self._stop('set_position: nobody subscribes to /course_localizer/initial_pose')
        elif a.kind == 'add_entity':
            self._add_box(self.sc.entity(a.entity), before_story=False)
        elif a.kind == 'delete_entity':
            self._remove_box(self.sc.entity(a.entity), check=True)
        elif a.kind == 'move_entity':
            self._start_move(a)
        elif a.kind not in ('wait', 'acquire_position'):
            raise ValueError(f'unknown action {a.kind}')

    # -- boxes -----------------------------------------------------------------

    def _add_box(self, e: Entity, before_story: bool):
        st = self._last
        rover_box = judges.polygon_distance(judges.rover_outline(st.x, st.y, st.yaw),
                                            judges.box_outline(e.pose.x, e.pose.y, e.pose.yaw, e.length_m, e.width_m))
        if rover_box <= 0.0:
            self._fail(before_story, f'{e.id} would stand on the rover ({e.position.label}; rover at '
                                     f'{Pose(st.x, st.y, st.yaw).text()})')
        self.added[e.id] = e
        try:
            self.world.spawn(e)
        except Exception as ex:   # noqa: BLE001
            self._fail(before_story, f'could not add {e.id}: {ex}')
        if not self._wait(f'{e.id} to appear', 1e9, lambda: self._has_model(e.model_name),
                          wall_s=ENTITY_WAIT_WALL_S):
            self._fail(before_story, f'{e.id} ({e.model_name}) did not appear in Gazebo')
        self.log(f'{e.id}: {e.length_m:g} x {e.width_m:g} x {e.height_m:g} m box at {e.position.label} '
                 f'{e.pose.text()}')

    # -- moving boxes (move_entity) -------------------------------------------

    def _start_move(self, a: Action):
        e = self.sc.entity(a.entity)
        if e.id not in self.added:
            self._stop(f'move_entity {e.id}: the box is not in the world (add it first)')
        pts = list(a.move.points)
        here = self.box_at[e.id]
        if math.hypot(pts[0][0] - here[0], pts[0][1] - here[1]) > 1e-3:
            # Not where the file left it (a move before this one halted or was replaced): from here.
            pts.insert(0, (here[0], here[1], math.atan2(pts[0][1] - here[1], pts[0][0] - here[0])))
        cum = [0.0]
        for p, q in zip(pts, pts[1:]):
            cum.append(cum[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
        rec = {'entity': e.id, 'act': self._act_label, 'start_t': self._now, 'end_t': None,
               'length_m': cum[-1], 'speed_mps': a.move.speed_mps, 'stop_decel_mps2': a.move.stop_decel_mps2,
               'to': list(pts[-1][:2]), 'halts': []}
        self.result.setdefault('moves', []).append(rec)
        self._moves[e.id] = {'rec': rec, 'pts': pts, 'cum': cum, 'v': a.move.speed_mps,
                             'a': a.move.stop_decel_mps2, 'tau': 0.0, 'last_t': self._now,
                             'yaw': here[2] if e.keep_yaw else None, 'halt': None}
        self.log(f'  {e.id} moves {cum[-1]:.2f} m at {a.move.speed_mps:g} m/s to {a.move.labels[-1]}')

    @staticmethod
    def move_distance(tau: float, length: float, v: float, decel: Optional[float]) -> Tuple[float, bool]:
        """(path covered, done) after tau seconds of moving: speed v from the start, without decel
        to the end at once, with decel braking so that it stands at the end."""
        if not decel:
            d = v * tau
            return min(d, length), d >= length - 1e-9
        cruise = max(0.0, length - v * v / (2.0 * decel))
        t1 = cruise / v
        if tau <= t1:
            return v * tau, False
        tb = min(tau - t1, v / decel)
        d = cruise + v * tb - 0.5 * decel * tb * tb
        return min(d, length), tb >= v / decel - 1e-9 or d >= length - 1e-9

    @staticmethod
    def move_pose(m: Dict[str, Any], d: float) -> Tuple[float, float, float]:
        pts, cum = m['pts'], m['cum']
        i = 0
        while i < len(cum) - 2 and cum[i + 1] < d:
            i += 1
        seg = cum[i + 1] - cum[i]
        f = 0.0 if seg <= 0.0 else min(1.0, max(0.0, (d - cum[i]) / seg))
        (x0, y0, h), (x1, y1, _) = pts[i], pts[i + 1]
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), h if m['yaw'] is None else m['yaw']

    def _step_moves(self, st):
        """Every MOVE_PERIOD_S of sim time: the next pose of each moving box, unless that pose
        would come within MOVE_HALT_M of the rover's outline (then it halts there)."""
        rover = None
        for eid, m in list(self._moves.items()):
            dt = st.sim_t - m['last_t']
            if dt < MOVE_PERIOD_S - 1e-6:
                continue
            m['last_t'] = st.sim_t
            d, done = self.move_distance(m['tau'] + dt, m['cum'][-1], m['v'], m['a'])
            x, y, yaw = self.move_pose(m, d)
            rover = rover or judges.rover_outline(st.x, st.y, st.yaw)
            gap = judges.polygon_distance(rover, judges.box_outline(x, y, yaw, *self.boxes[eid]))
            if gap <= MOVE_HALT_M:
                if m['halt'] is None:
                    m['halt'] = {'t': st.sim_t, 'until': None, 'clearance_m': gap}
                    m['rec']['halts'].append(m['halt'])
                    self.log(f'  {eid} halts: its next pose is {gap:.3f} m from the rover '
                             f'(halts at {MOVE_HALT_M:g} m)')
                continue
            if m['halt'] is not None:
                m['halt']['until'] = st.sim_t
                m['halt'] = None
                self.log(f'  {eid} goes on')
            m['tau'] += dt
            try:
                self.world.move(ENTITY_PREFIX + eid, x, y, yaw)
            except Exception as ex:   # noqa: BLE001
                self._moves.pop(eid, None)
                self._stop(f'could not move {eid}: {ex}')
            self.box_at[eid] = (x, y, yaw)
            if done:
                m['rec']['end_t'] = st.sim_t
                del self._moves[eid]
                self.log(f'  {eid} stands at the end of its path')

    def _remove_box(self, e: Entity, check: bool) -> Optional[str]:
        """Remove a box; returns a problem text (or stops the run when check)."""
        self._moves.pop(e.id, None)
        problem = None
        try:
            self.world.remove(e.model_name)
        except Exception as ex:   # noqa: BLE001
            problem = f'could not remove {e.id}: {ex}'
        if problem is None:
            gone = self._wait(f'{e.id} to go', 1e9, lambda: self._model_gone(e.model_name),
                              check=check, wall_s=ENTITY_WAIT_WALL_S)
            if gone:
                self.added.pop(e.id, None)
                self.log(f'{e.id} removed')
                return None
            problem = f'{e.id} ({e.model_name}) is still in Gazebo after the remove'
        if check:
            self._stop(problem)
        return problem

    # -- end -------------------------------------------------------------------

    def _disarm(self, end: Dict[str, Any]) -> Optional[str]:
        """Forced disarm (with zero velocity), sent again every second until a vehicle_status
        received after the first command says disarmed; at most DISARM_WAIT_S of sim time
        (DISARM_WAIT_WALL_S of wall time if sim time stands still)."""
        t0, w0 = self._now, self._mono()
        p = self.rover.px4()
        count0 = p.count if p is not None else -1
        sends, last, last_wall = 0, -math.inf, -math.inf
        disarmed = False
        while True:
            if self._now - last >= DISARM_RESEND_S or self._mono() - last_wall >= 2.0 * DISARM_RESEND_S:
                self.rover.send_disarm()
                sends += 1
                last, last_wall = self._now, self._mono()
            self._tick(check=False)
            p = self.rover.px4()
            if p is not None and p.count > count0 and p.arming_state != 2:
                disarmed = True
                break
            if self._now - t0 > DISARM_WAIT_S or self._mono() - w0 > DISARM_WAIT_WALL_S:
                break
        end['disarm'] = {'commands': sends, 'arming_state': p.arming_state if p else None,
                         'after_s': self._now - t0}
        if not disarmed:
            return 'PX4 did not report disarmed after the forced disarm'
        self.log(f'end: disarmed ({sends} command{"s" if sends > 1 else ""})')
        return None

    def _end(self) -> List[str]:
        """Always: cancel a running goal, forced disarm, wait for PX4 to report it, remove the boxes,
        upright check. Returns what could not be done."""
        self._act_label = 'end'
        self._lane_guard = False
        self._moves.clear()          # the boxes stand where they are
        end: Dict[str, Any] = {}
        self.result['end'] = end
        problems: List[str] = []
        try:
            g = self.rover.goal()
            if g is not None and not g.done:
                self.log('end: cancelling the goal')
                end['goal_cancelled'] = self.rover.cancel_goal()
                self._wait('the goal to end', GOAL_END_WAIT_S, lambda: (self.rover.goal() or g).done, check=False,
                           wall_s=2 * GOAL_END_WAIT_S + 5)
                g2 = self.rover.goal()
                end['goal_after_cancel'] = g2.status if g2 else None
        except Exception as e:   # noqa: BLE001
            problems.append(f'goal cancel failed: {e!r}')
        try:
            if self._arm_tried or self._armed():
                problem = self._disarm(end)
                if problem:
                    problems.append(problem)
        except Exception as e:   # noqa: BLE001
            problems.append(f'disarm failed: {e!r}')
        for e in list(self.added.values()):
            try:
                st = self.truth.latest()
                fresh = st is not None and self._mono() - st.wall_t <= FEED_SILENT_WALL_S
                if fresh and e.model_name not in st.names:
                    self.added.pop(e.id, None)   # never appeared, or already gone
                    continue
                p = self._remove_box(e, check=False)
                if p:
                    problems.append(p)
            except Exception as ex:   # noqa: BLE001
                problems.append(f'could not remove {e.id}: {ex!r}')
        end['boxes_left'] = sorted(self.added)
        if self.result.get('moves'):
            end['pose_requests'] = dict(getattr(self.world, 'pose_answers', {}))
        close = getattr(self.world, 'close', None)
        if close is not None:
            try:
                close()
            except Exception as ex:   # noqa: BLE001
                problems.append(f'could not end the pose helper: {ex!r}')
        st = self.truth.latest()
        if st is None or self._mono() - st.wall_t > FEED_SILENT_WALL_S:
            problems.append('no pose from Gazebo for the upright check')
        else:
            tilt = math.degrees(max(abs(st.roll), abs(st.pitch)))
            end['upright_after'] = {'roll_deg': math.degrees(st.roll), 'pitch_deg': math.degrees(st.pitch)}
            if tilt > UPRIGHT_DEG:
                problems.append(f'not upright at the end: roll {math.degrees(st.roll):.1f} deg, '
                                f'pitch {math.degrees(st.pitch):.1f} deg')
        end['problems'] = problems
        # After the rover is stopped and disarmed (a backtrace halts PX4 while gdb reads it).
        pf = self.result.get('px4_failure') or {}
        if pf.get('kind') in ('health', 'drive') and self._evidence is not None:
            self.log("end: collecting PX4's work queue status, perf counters and thread backtrace")
            try:
                self.result['px4_evidence'] = self._evidence(pf['kind'])
            except Exception as e:   # noqa: BLE001 - evidence must not hide the verdict
                self.result['px4_evidence'] = {'error': repr(e)}
        return problems
