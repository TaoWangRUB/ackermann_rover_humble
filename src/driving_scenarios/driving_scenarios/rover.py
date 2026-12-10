"""The ROS side of the runner: arm, disarm, goal, cancel, localizer status, set position, TF.

Talks to the stack directly in the session's DDS domain, as the Control Center's
telemetry_publisher does on the rover (not through MQTT: a command to the broker reaches
whichever rover listens there):

- arm: one px4_msgs/VehicleCommand COMPONENT_ARM_DISARM, param1 1 (handle_arm);
- disarm: a zero TwistStamped on /cmd_vel, then the forced disarm, param1 0, param2 21196
  (send_disarm_attempt; PX4 refuses a plain disarm while it thinks the rover is flying);
- goal: nav2_msgs/action/NavigateToPose in frame course, stamp zero (the navigator then
  uses the newest transform; this node runs on sim time, but a zero stamp needs no clock);
- the course position: /course_localizer/status (latched) and /course_localizer/initial_pose;
- PX4's health: vehicle_status and failsafe_flags; the commanded speed: /cmd_vel.

One node, spun by its own thread; the methods are called from the runner's thread.
"""

import math
import re
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

ARM_DISARM = 400                  # px4_msgs VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
FORCE_DISARM = 21196.0            # param2 of a forced disarm
ARMING_STATE_ARMED = 2
ARMING_STATE_DISARMED = 1
ACK_RESULTS = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed',
               5: 'in progress', 6: 'cancelled', 7: 'command long only', 8: 'command int only',
               9: 'unsupported frame'}

_POSITION = re.compile(r'(?:^|;)position=([a-z]*)')
_SOURCE = re.compile(r'(?:^|;)source=([a-z_]*)')


@dataclass
class Px4State:
    arming_state: int
    nav_state: int
    pre_flight_checks_pass: bool
    count: int                    # vehicle_status messages so far
    topic: str
    failsafe: bool = False        # PX4 took a failsafe action (hold, return, land, disarm, ...)
    failure_detector_status: int = 0


@dataclass
class FailsafeState:
    flags: Dict[str, Any]         # px4_msgs/FailsafeFlags: every bool field, and battery_warning
    count: int                    # failsafe_flags messages so far


@dataclass
class CommandState:
    linear_x: float               # the newest /cmd_vel (TwistStamped), m/s
    angular_z: float
    wall_t: float                 # monotonic wall time it arrived
    count: int


@dataclass
class LocalizerState:
    position: Optional[str]       # unknown / unconfirmed / confirmed (None: not in the text)
    source: Optional[str]
    text: str
    count: int


@dataclass
class GoalState:
    status: str                   # sending, active, succeeded, aborted, canceled, rejected, lost
    error_code: Optional[int] = None
    error_msg: str = ''
    recoveries: Optional[int] = None
    sent_wall: float = 0.0
    result_wall: Optional[float] = None

    @property
    def done(self) -> bool:
        return self.status in ('succeeded', 'aborted', 'canceled', 'rejected', 'lost')

    def as_dict(self) -> Dict[str, Any]:
        return {'status': self.status, 'error_code': self.error_code, 'error_msg': self.error_msg,
                'recoveries': self.recoveries}


def parse_status(text: str) -> Tuple[Optional[str], Optional[str]]:
    """position and source of a /course_localizer/status text."""
    p = _POSITION.search(text)
    s = _SOURCE.search(text)
    return (p.group(1) if p else None), (s.group(1) if s else None)


class RosRover:
    def __init__(self, node_name: str = 'driving_scenario_runner', course_frame: str = 'course',
                 base_frame: str = 'ackermann/base_link'):
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
        from nav2_msgs.action import NavigateToPose
        from px4_msgs.msg import FailsafeFlags, VehicleCommand, VehicleCommandAck, VehicleStatus
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_action_status_default, qos_profile_sensor_data)
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener

        self._rclpy = rclpy
        self._msgs = {'VehicleCommand': VehicleCommand, 'TwistStamped': TwistStamped,
                      'PoseWithCovarianceStamped': PoseWithCovarianceStamped, 'NavigateToPose': NavigateToPose}
        self.course_frame = course_frame
        self.base_frame = base_frame
        # The runner handles SIGINT and SIGTERM itself (cancel, disarm, result): rclpy must not
        # shut its context down on them first.
        self._context = rclpy.context.Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(node_name, context=self._context, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._lock = threading.Lock()
        n = self.node

        def versioned(base, msg):
            v = getattr(msg, 'MESSAGE_VERSION', 0)
            return [base + f'_v{v}', base] if v else [base]

        self._cmd_pubs = [n.create_publisher(VehicleCommand, t, 10)
                          for t in versioned('/fmu/in/vehicle_command', VehicleCommand)]
        self._twist_pub = n.create_publisher(TwistStamped, '/cmd_vel', 10)
        self._pose_pub = n.create_publisher(PoseWithCovarianceStamped, '/course_localizer/initial_pose', 10)

        self._px4: Optional[Px4State] = None
        self._px4_count = 0
        self._acks: List[Tuple[float, int, int]] = []     # (wall, command, result)
        for t in versioned('/fmu/out/vehicle_status', VehicleStatus):
            n.create_subscription(VehicleStatus, t, self._status_cb(t), qos_profile_sensor_data)
        for t in versioned('/fmu/out/vehicle_command_ack', VehicleCommandAck):
            n.create_subscription(VehicleCommandAck, t, self._on_ack, qos_profile_sensor_data)
        self._flag_names = [k for k, typ in FailsafeFlags.get_fields_and_field_types().items()
                            if typ == 'boolean'] + ['battery_warning']
        self._flags: Optional[FailsafeState] = None
        self._flags_count = 0
        for t in versioned('/fmu/out/failsafe_flags', FailsafeFlags):
            n.create_subscription(FailsafeFlags, t, self._on_flags, qos_profile_sensor_data)
        # What the drive mode gets: collision_monitor's output (it also carries this runner's
        # own zero velocity at the end).
        self._cmd: Optional[CommandState] = None
        self._cmd_count = 0
        n.create_subscription(TwistStamped, '/cmd_vel', self._on_cmd, qos_profile_sensor_data)

        self._loc: Optional[LocalizerState] = None
        self._loc_count = 0
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(String, '/course_localizer/status', self._on_localizer, latched)

        self._foreign_goals: Dict[bytes, int] = {}
        n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self._on_goal_status,
                              qos_profile_action_status_default)

        self._client = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        self._goal: Optional[GoalState] = None
        self._goal_handle = None
        self._own_goal_ids: set = set()

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, n, spin_thread=False)

        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(n)
        self._spinning = True
        self._thread = threading.Thread(target=self._spin, name='driving_scenario_ros', daemon=True)
        self._thread.start()

    # -- spinning ------------------------------------------------------------

    def _spin(self):
        while self._spinning and self._context.ok():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception:   # noqa: BLE001 - a shut-down context ends the loop
                if not self._context.ok():
                    break

    def close(self):
        self._spinning = False
        self._thread.join(timeout=2.0)
        try:
            self._executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
        finally:
            if self._context.ok():
                self._rclpy.shutdown(context=self._context)

    # -- callbacks -----------------------------------------------------------

    def _status_cb(self, topic):
        def cb(m):
            with self._lock:
                self._px4_count += 1
                self._px4 = Px4State(m.arming_state, m.nav_state, bool(m.pre_flight_checks_pass),
                                     self._px4_count, topic, bool(m.failsafe), int(m.failure_detector_status))
        return cb

    def _on_flags(self, m):
        flags = {k: getattr(m, k) for k in self._flag_names}
        flags = {k: (int(v) if k == 'battery_warning' else bool(v)) for k, v in flags.items()}
        with self._lock:
            self._flags_count += 1
            self._flags = FailsafeState(flags, self._flags_count)

    def _on_cmd(self, m):
        with self._lock:
            self._cmd_count += 1
            self._cmd = CommandState(float(m.twist.linear.x), float(m.twist.angular.z), time.monotonic(),
                                     self._cmd_count)

    def _on_ack(self, m):
        if m.command == ARM_DISARM:
            with self._lock:
                self._acks.append((time.monotonic(), m.command, m.result))

    def _on_localizer(self, m):
        pos, src = parse_status(m.data)
        with self._lock:
            self._loc_count += 1
            self._loc = LocalizerState(pos, src, m.data, self._loc_count)

    def _on_goal_status(self, m):
        from action_msgs.msg import GoalStatus
        running = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
        with self._lock:
            self._foreign_goals = {bytes(s.goal_info.goal_id.uuid): s.status for s in m.status_list
                                   if s.status in running}

    # -- what the runner reads ---------------------------------------------

    def px4(self) -> Optional[Px4State]:
        with self._lock:
            return self._px4

    def px4_flags(self) -> Optional[FailsafeState]:
        with self._lock:
            return self._flags

    def command(self) -> Optional[CommandState]:
        with self._lock:
            return self._cmd

    def localizer(self) -> Optional[LocalizerState]:
        with self._lock:
            return self._loc

    def server_ready(self) -> bool:
        return self._client.server_is_ready()

    def other_goal_running(self) -> bool:
        """A NavigateToPose goal not sent by this runner is accepted, running or cancelling."""
        with self._lock:
            return any(gid not in self._own_goal_ids for gid in self._foreign_goals)

    def missing(self, need_initial_pose: bool) -> List[str]:
        """What the runner needs and does not see yet (plain words)."""
        out = []
        if not self.server_ready():
            out.append('Nav2 action server navigate_to_pose')
        if self.localizer() is None:
            out.append('localizer status (/course_localizer/status)')
        if self.px4() is None:
            out.append('PX4 vehicle status (/fmu/out/vehicle_status*)')
        if self.px4_flags() is None:
            out.append('PX4 failsafe flags (/fmu/out/failsafe_flags)')
        if sum(p.get_subscription_count() for p in self._cmd_pubs) == 0:
            out.append('a PX4 subscriber of /fmu/in/vehicle_command')
        if need_initial_pose and self._pose_pub.get_subscription_count() == 0:
            out.append('a subscriber of /course_localizer/initial_pose (course_localizer)')
        return out

    def arm_answers(self, since_wall: float) -> List[str]:
        with self._lock:
            return [ACK_RESULTS.get(r, f'result {r}') for t, _, r in self._acks if t >= since_wall]

    def parameters(self, keys: List[str], timeout_s: float = 5.0) -> Dict[str, Any]:
        """Read stack parameters ('node/name') through each node's get_parameters service.
        A parameter that is not declared, or a node that does not answer within the time,
        gives None."""
        from rcl_interfaces.srv import GetParameters
        from rclpy.parameter import parameter_value_to_python
        by_node: Dict[str, List[str]] = {}
        for k in keys:
            node, name = k.rsplit('/', 1)
            by_node.setdefault(node, []).append(name)
        out: Dict[str, Any] = {k: None for k in keys}
        end = time.monotonic() + timeout_s
        for node, names in by_node.items():
            cli = self.node.create_client(GetParameters, f'/{node}/get_parameters')
            try:
                if not cli.wait_for_service(timeout_sec=max(0.2, end - time.monotonic())):
                    continue
                fut = cli.call_async(GetParameters.Request(names=names))
                until = max(end, time.monotonic() + 0.5)
                while not fut.done() and time.monotonic() < until:
                    time.sleep(0.01)
                if not fut.done() or fut.result() is None:
                    continue
                for name, pv in zip(names, fut.result().values):
                    v = parameter_value_to_python(pv)
                    out[f'{node}/{name}'] = list(v) if isinstance(v, (list, tuple)) else v
            finally:
                self.node.destroy_client(cli)
        return out

    # -- commands ------------------------------------------------------------

    def _vehicle_command(self, param1: float, param2: float = 0.0):
        VehicleCommand = self._msgs['VehicleCommand']
        c = VehicleCommand()
        c.timestamp = self.node.get_clock().now().nanoseconds // 1000   # PX4 uses microseconds
        c.command = ARM_DISARM
        c.param1 = param1
        c.param2 = param2
        c.target_system = 1
        c.target_component = 1
        c.source_system = 1
        c.source_component = 1
        c.from_external = True
        for p in self._cmd_pubs:
            p.publish(c)

    def send_arm(self):
        self._vehicle_command(1.0)

    def send_disarm(self):
        """Zero velocity first, so the drive mode stops the motor even before PX4 disarms, then
        the forced disarm."""
        tw = self._msgs['TwistStamped']()
        tw.header.stamp = self.node.get_clock().now().to_msg()
        tw.header.frame_id = 'base_link'
        self._twist_pub.publish(tw)
        self._vehicle_command(0.0, FORCE_DISARM)

    def set_position(self, x: float, y: float, yaw: float, sigma_xy: Optional[float] = None,
                     sigma_yaw: Optional[float] = None) -> int:
        """Publish a start position to the localizer (frame course). All-zero covariance means
        the localizer's default sigmas. Returns the number of subscribers it went to."""
        m = self._msgs['PoseWithCovarianceStamped']()
        m.header.frame_id = self.course_frame
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        if sigma_xy is not None:
            m.pose.covariance[0] = sigma_xy ** 2
            m.pose.covariance[7] = sigma_xy ** 2
        if sigma_yaw is not None:
            m.pose.covariance[35] = sigma_yaw ** 2
        self._pose_pub.publish(m)
        return self._pose_pub.get_subscription_count()

    def send_goal(self, x: float, y: float, yaw: float) -> None:
        NavigateToPose = self._msgs['NavigateToPose']
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.course_frame   # stamp zero: the newest transform
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        state = GoalState('sending', sent_wall=time.monotonic())
        with self._lock:
            self._goal = state
            self._goal_handle = None
        fut = self._client.send_goal_async(goal, feedback_callback=self._feedback_cb(state))
        fut.add_done_callback(self._response_cb(state))

    def _feedback_cb(self, state):
        def cb(fb):
            with self._lock:
                state.recoveries = int(fb.feedback.number_of_recoveries)
        return cb

    def _response_cb(self, state):
        def cb(fut):
            try:
                handle = fut.result()
            except Exception as e:   # noqa: BLE001
                with self._lock:
                    state.status, state.error_msg, state.result_wall = 'lost', str(e), time.monotonic()
                return
            with self._lock:
                if handle is None or not handle.accepted:
                    state.status, state.result_wall = 'rejected', time.monotonic()
                    return
                self._own_goal_ids.add(bytes(handle.goal_id.uuid))
                if state is self._goal:
                    self._goal_handle = handle
                if state.status == 'sending':
                    state.status = 'active'
            handle.get_result_async().add_done_callback(self._result_cb(state))
        return cb

    def _result_cb(self, state):
        from action_msgs.msg import GoalStatus
        names = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
                 GoalStatus.STATUS_CANCELED: 'canceled'}

        def cb(fut):
            try:
                r = fut.result()
            except Exception as e:   # noqa: BLE001
                with self._lock:
                    state.status, state.error_msg, state.result_wall = 'lost', str(e), time.monotonic()
                return
            with self._lock:
                state.status = names.get(r.status, f'status {r.status}')
                state.error_code = int(r.result.error_code)
                state.error_msg = r.result.error_msg
                state.result_wall = time.monotonic()
        return cb

    def goal(self) -> Optional[GoalState]:
        with self._lock:
            return None if self._goal is None else GoalState(**self._goal.__dict__)

    def clear_goal(self):
        with self._lock:
            self._goal = None
            self._goal_handle = None

    def cancel_goal(self) -> bool:
        """Cancel this runner's goal if it runs; True if a cancel was sent."""
        with self._lock:
            handle, state = self._goal_handle, self._goal
        if state is None or state.done:
            return False
        if handle is None:
            # Accepted soon, or refused: cancel as soon as the answer is there.
            end = time.monotonic() + 2.0
            while handle is None and time.monotonic() < end and not state.done:
                time.sleep(0.02)
                with self._lock:
                    handle = self._goal_handle
            if handle is None:
                return False
        handle.cancel_goal_async()
        return True

    # -- TF ------------------------------------------------------------------

    def estimate(self) -> Optional[Tuple[float, float, float, float]]:
        """The stack's own base_link in the course frame (newest transform): x, y, yaw and the
        transform's stamp (sim s), or None while the chain course -> base_link is incomplete."""
        from rclpy.time import Time
        try:
            t = self._tf.lookup_transform(self.course_frame, self.base_frame, Time())
        except Exception:   # noqa: BLE001 - not known yet
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return t.transform.translation.x, t.transform.translation.y, yaw, stamp
