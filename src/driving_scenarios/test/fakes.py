"""Fakes for the runner tests: a sim clock with a rover that drives straight to its goal,
the pose feed, the world's boxes and a straight lane. No ROS, no Gazebo."""

import math

from driving_scenarios.rover import CommandState, FailsafeState, GoalState, LocalizerState, Px4State
from driving_scenarios.scenario import ENTITY_PREFIX
from driving_scenarios.truth import TruthState

SESSION = {'SESSION_NAME': 'sim_session_71', 'COURSE_NAME': 'hall', 'LANE_CONTROLLER': 'frenet',
           'COURSE_MARKERS': 'off', 'SPEED_PROFILE': 'rover', 'DOMAIN': '71', 'GZ_PARTITION': 'sim_session_71',
           'WORLD': 'warehouse'}
ENVIRON = {'ROS_DOMAIN_ID': '71', 'GZ_PARTITION': 'sim_session_71'}


class FakeSim:
    """Sim time, wall time and the rover's true pose. sleep() advances both (real time factor
    rtf) and lets the rover drive; hooks run once when sim time reaches their time."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, rtf=1.0, speed=0.5):
        self.t = 100.0
        self.wall = 1000.0
        self.x, self.y, self.yaw = x, y, yaw
        self.roll = self.pitch = 0.0
        self.rtf = rtf
        self.speed = speed
        self.boxes = {}            # model name -> (x, y, yaw)
        self.hooks = []            # [sim t, callable]
        self.feed_stopped_at = None   # wall time the pose feed went silent
        self.rover = None

    def at(self, t, fn):
        self.hooks.append([t, fn])

    def sleep(self, dt):
        self.wall += dt
        if self.feed_stopped_at is not None:
            return                 # Gazebo stands still: no sim time either
        dts = dt * self.rtf
        self.t += dts
        if self.rover is not None:
            self.rover.step(dts)
        for h in list(self.hooks):
            if self.t >= h[0]:
                self.hooks.remove(h)
                h[1]()

    def monotonic(self):
        return self.wall


class FakeTruth:
    def __init__(self, sim):
        self.sim = sim
        self._last = None

    def latest(self):
        s = self.sim
        if s.feed_stopped_at is not None:
            return self._last
        self._last = TruthState(sim_t=s.t, wall_t=s.wall, x=s.x, y=s.y, yaw=s.yaw, roll=s.roll, pitch=s.pitch,
                                names=frozenset(['ackermann', *s.boxes]),
                                entities={n[len(ENTITY_PREFIX):]: p for n, p in s.boxes.items()})
        return self._last


class FakeWorld:
    def __init__(self, sim):
        self.sim = sim
        self.spawned = []
        self.removed = []
        self.moves = []            # (sim t, model, x, y, yaw) of each pose request
        self.fail_spawn = False

    def spawn(self, entity):
        if self.fail_spawn:
            raise RuntimeError('create refused')
        self.spawned.append(entity.model_name)
        self.sim.boxes[entity.model_name] = (entity.pose.x, entity.pose.y, entity.pose.yaw)

    def move(self, name, x, y, yaw):
        self.moves.append((self.sim.t, name, x, y, yaw))
        if name not in self.sim.boxes:
            raise RuntimeError(f'no model {name}')
        self.sim.boxes[name] = (x, y, yaw)

    def remove(self, name):
        self.removed.append(name)
        if name not in self.sim.boxes:
            raise RuntimeError(f'no model {name}')
        del self.sim.boxes[name]


class FakeLanes:
    """One straight lane along the x axis (y = 0), driven in +x."""

    def locate(self, x, y, yaw=None):
        return {'piece': 'L0', 'section': 'straight', 'offset': y, 'distance': abs(y)}


# PX4's failsafe flags as the simulator has them while healthy: no RC, GCS, offboard link or
# mission (as in the PX4 log of 2026-12-10).
HEALTHY_FLAGS = {'angular_velocity_invalid': False, 'attitude_invalid': False, 'local_position_invalid': False,
                 'local_velocity_invalid': False, 'global_position_invalid': False, 'home_position_invalid': False,
                 'auto_mission_missing': True, 'offboard_control_signal_lost': True,
                 'manual_control_signal_lost': True, 'gcs_connection_lost': True, 'battery_warning': 0,
                 'battery_low_remaining_time': False, 'battery_unhealthy': False, 'fd_critical_failure': False,
                 'fd_esc_arming_failure': False, 'fd_imbalanced_prop': False, 'fd_motor_failure': False}


class FakeRover:
    """Arms at once (unless arm_refused), drives straight to a goal at the sim's speed and stops
    stop_short_m before it; refuses goals (91) while the position is not confirmed; a cancel
    ends the goal at once and the rover rolls cancel_roll_m further.

    PX4: failsafe flags (flags), vehicle_status.failsafe (failsafe); stuck: the drive gets its
    command but the rover does not move; start_delay_s: the rover moves that long after the
    command first comes. The command (/cmd_vel) is the sim's speed while a goal drives, else 0."""

    def __init__(self, sim, position='confirmed'):
        self.sim = sim
        sim.rover = self
        self.armed = False
        self.arm_refused = False
        self.arm_commands = 0
        self.disarm_commands = 0
        self.position = position
        self.px4_count = 0
        self.goal_state = None
        self.target = None
        self.goals = []
        self.cancels = 0
        self.stop_short_m = 0.03
        self.cancel_roll_m = 0.10
        self._rolling = 0.0
        self.server = True
        self.missing_list = []
        self.foreign_goal = False
        self.set_positions = []
        self.after_set_position = 'unconfirmed'
        self.raise_in_estimate_at = None
        self.flags = dict(HEALTHY_FLAGS)
        self.flags_count = 0
        self.failsafe = False
        self.stuck = False
        self.start_delay_s = 0.0
        self._commanded_for = 0.0
        self.cmd = 0.0
        self.cmd_wall = None
        self.cmd_count = 0
        self.publishing = True     # False: no /cmd_vel comes any more (the last one ages)
        # The stack's parameters as the simulator ran them at the start of this change
        # (nav2_params.yaml, the lane overlay, the reversible launch values).
        self.params = {
            'controller_server/controller_frequency': 10.0,
            'controller_server/FollowLane.max_speed_mps': 0.30,
            'controller_server/FollowLane.min_speed_mps': 0.30,
            'controller_server/FollowLane.max_accel_mps2': 0.5,
            'controller_server/FollowLane.max_decel_mps2': 0.5,
            'controller_server/FollowLane.max_lateral_accel_mps2': 1.0,
            'velocity_smoother/max_velocity': [0.5, 0.0, 2.0],
            'velocity_smoother/max_accel': [2.5, 0.0, 3.2],
            'velocity_smoother/max_decel': [-2.5, 0.0, -3.2],
        }

    # sim side
    def step(self, dt):
        self.px4_count += 1
        g = self.goal_state
        if g is not None and g.status == 'sending':
            if self.position != 'confirmed':
                g.status, g.error_code = 'aborted', 91
                g.error_msg = f'course position {self.position}: lane goals need a confirmed position'
                g.result_wall = self.sim.wall
            else:
                g.status = 'active'
        s = self.sim
        self.flags_count += 1
        driving = g is not None and g.status == 'active' and self.armed
        if self.publishing:
            self.cmd = s.speed if driving else 0.0
            self.cmd_wall = s.wall
            self.cmd_count += 1
        self._commanded_for = self._commanded_for + dt if driving else 0.0
        if driving and not self.stuck and self._commanded_for > self.start_delay_s:
            tx, ty, tyaw = self.target
            dx, dy = tx - s.x, ty - s.y
            d = math.hypot(dx, dy)
            if d <= self.stop_short_m + 1e-9:
                g.status, g.error_code, g.result_wall = 'succeeded', 0, s.wall
            else:
                step = min(s.speed * dt, d - self.stop_short_m)
                s.yaw = math.atan2(dy, dx)
                s.x += step * dx / d
                s.y += step * dy / d
        elif self._rolling > 0.0 and self.armed:
            step = min(s.speed * dt, self._rolling)
            s.x += step * math.cos(s.yaw)
            s.y += step * math.sin(s.yaw)
            self._rolling -= step

    # rover interface
    def px4(self):
        return Px4State(2 if self.armed else 1, 0, not self.flags.get('battery_unhealthy'), self.px4_count, 'fake',
                        self.failsafe, 0)

    def px4_flags(self):
        return FailsafeState(dict(self.flags), self.flags_count)

    def command(self):
        if self.cmd_wall is None:
            return None
        return CommandState(self.cmd, 0.0, self.cmd_wall, self.cmd_count)

    def localizer(self):
        return LocalizerState(self.position, 'place', f'position={self.position};source=place', 1)

    def server_ready(self):
        return self.server

    def other_goal_running(self):
        return self.foreign_goal

    def missing(self, need_initial_pose):
        return list(self.missing_list)

    def arm_answers(self, since_wall):
        return ['denied'] if self.arm_refused else ['accepted']

    def parameters(self, keys, timeout_s=5.0):
        return {k: self.params.get(k) for k in keys}

    def send_arm(self):
        self.arm_commands += 1
        if not self.arm_refused:
            self.armed = True

    def send_disarm(self):
        self.disarm_commands += 1
        self.armed = False
        self._rolling = 0.0

    def set_position(self, x, y, yaw, sigma_xy=None, sigma_yaw=None):
        self.set_positions.append((x, y, yaw))
        self.position = self.after_set_position
        return 1

    def send_goal(self, x, y, yaw):
        self.target = (x, y, yaw)
        self.goal_state = GoalState('sending', sent_wall=self.sim.wall, recoveries=0)
        self.goals.append((x, y, yaw))

    def goal(self):
        return None if self.goal_state is None else GoalState(**self.goal_state.__dict__)

    def clear_goal(self):
        self.goal_state = None

    def cancel_goal(self):
        g = self.goal_state
        if g is None or g.done:
            return False
        self.cancels += 1
        g.status, g.error_code, g.result_wall = 'canceled', 0, self.sim.wall
        self._rolling = self.cancel_roll_m
        return True

    def estimate(self):
        if self.raise_in_estimate_at is not None and self.sim.t >= self.raise_in_estimate_at:
            self.raise_in_estimate_at = None
            raise RuntimeError('estimate broke')
        s = self.sim
        return s.x + 0.01 * math.cos(s.yaw), s.y + 0.01 * math.sin(s.yaw), s.yaw, s.t


def make_runner(scenario, sim=None, rover=None, session=None, environ=None, **kw):
    from driving_scenarios.runner import Runner
    sim = sim or FakeSim()
    rover = rover or FakeRover(sim)
    truth = FakeTruth(sim)
    world = FakeWorld(sim)
    lines = []
    runner = Runner(scenario, rover, truth, world, FakeLanes(), session or dict(SESSION), environ or dict(ENVIRON),
                    sleep=sim.sleep, monotonic=sim.monotonic, poll_s=0.01, log=lines.append, **kw)
    return runner, sim, rover, world, lines
