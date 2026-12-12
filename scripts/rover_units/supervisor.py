#!/usr/bin/env python3
"""The rover supervisor (rover-supervisor.service): restarts a part of the
stack that failed or that runs without delivering, within fixed limits, and
never while the rover is armed.

    supervisor.py [--mode active|dry-run|off] [--feed-user USER]
    supervisor.py --cleanup         # ExecStopPost: stop a feed left behind

This file is the process: it starts health_feed.py in the container, reads its
lines, reads the unit states (`systemctl show`), asks supervisor_policy.py once
a second, runs the steps of an action (`systemctl reset-failed / stop / start /
restart`), writes the state file and logs one line per decision. Every rule
(what counts as a symptom, how long, how often, the T265's stop / 20 s / start)
is in supervisor_policy.py, which has no I/O and is what the tests cover.

Mode, from ROVER_SUPERVISOR_MODE (set it in /etc/default/rover-stack):
    active    act (the default; needs root)
    dry-run   decide and log "would ...", run nothing
    off       stay idle
Anything else, and `active` without root, runs as dry-run and says so.

Pause, for work on a unit by hand: a unit you stop looks to the supervisor
like one that never started, and it starts it again after 30 s.

    touch /dev/shm/rover_units/supervisor.pause     # nothing is done while it exists
    rm /dev/shm/rover_units/supervisor.pause        # symptoms are counted from zero again

Files in /dev/shm/rover_units (shared with the container, gone at a reboot):
    supervisor.state    read by rover_monitor for the readiness verdict; key=value
                        lines, rewritten every 2 s, removed when the supervisor stops
    supervisor.history  tries of the last hour, parts given up on, last known
                        armed state; kept across a restart of the supervisor so
                        that a crash cannot spend the limits twice. A run in
                        another mode (dry-run, then active) keeps only the
                        armed state from it
    supervisor.pause    see above
    supervisor.lock     one supervisor at a time

Why root, and how the feed still runs as the stack's user: see
scripts/systemd/units/rover-supervisor.service.in.

Python 3.6 or later, standard library only: the host's own Python, which is
3.8 on the Xavier and 3.6 on a Jetson with L4T 32 (Ubuntu 18.04). So no
`from __future__ import annotations` and nothing the library got after 3.6.
"""

import sys

# Started as root from the user's checkout: a root-owned __pycache__ there
# could not be removed by the user (git clean and rsync --delete would fail).
sys.dont_write_bytecode = True

import argparse  # noqa: E402
import fcntl  # noqa: E402
import json  # noqa: E402
import os  # noqa: E402
import pwd  # noqa: E402
import re  # noqa: E402
import select  # noqa: E402
import shutil  # noqa: E402
import signal  # noqa: E402
import subprocess  # noqa: E402
import time  # noqa: E402
from typing import Any, Callable, Dict, List, Optional, Tuple  # noqa: E402

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
import supervisor_policy as policy  # noqa: E402

RUN_DIR = '/dev/shm/rover_units'
FEED_NAME = 'supervisor-feed'
# The checkout is mounted at /workspace in the container (docker-compose.yml).
FEED_IN_CONTAINER = '/workspace/scripts/rover_units/health_feed.py'
MODES = ('active', 'dry-run', 'off')

TICK_S = 1.0              # one decision a second
BUSY_POLL_S = 0.2         # while an action runs, its steps are checked this often
STATE_PERIOD_S = 2.0      # the state file is rewritten at least this often
WANTS_PERIOD_S = 30.0     # how often the target's unit list is read again
SHOW_TIMEOUT_S = 10.0
FEED_QUIET_S = 15.0       # a feed that prints nothing for this long is restarted
FEED_RETRY_S = (5.0, 10.0, 20.0, 40.0, 60.0)    # pause before each further start
FEED_NOTES = 5            # lines of a feed start that are not JSON and are logged

SHOW_PROPERTIES = 'Id,LoadState,ActiveState,SubState,Result,Job'
_ROVER_SERVICE = re.compile(r'^rover-[A-Za-z0-9_.@-]+\.service$')


def log(text):
    # type: (str) -> None
    """One line to the journal. journald adds the time."""
    print('[supervisor] %s' % text, flush=True)


# ── systemd ──────────────────────────────────────────────────────────────
def parse_show(text):
    # type: (str) -> Dict[str, policy.UnitState]
    """`systemctl show -p Id,LoadState,... UNIT...`: one block of Key=Value
    lines per unit, blocks separated by an empty line, keys in systemd's own
    order. systemd 245 leaves out a property that is empty (Job without a
    job), newer ones print `Job=`: both mean "none"."""
    units = {}      # type: Dict[str, policy.UnitState]
    for block in text.split('\n\n'):
        props = {}  # type: Dict[str, str]
        for line in block.splitlines():
            key, sep, value = line.partition('=')
            if sep:
                props[key.strip()] = value.strip()
        name = props.get('Id')
        if name:
            units[name] = policy.UnitState(
                load=props.get('LoadState', ''), active=props.get('ActiveState', ''),
                sub=props.get('SubState', ''), result=props.get('Result', ''),
                job=props.get('Job', ''))
    return units


def parse_wants(text):
    # type: (str) -> List[str]
    """The rover units the target pulls in (`systemctl show -p Wants TARGET`).
    A unit that was disabled is not in there, and is none of our business;
    neither are the units of policy.UNSUPERVISED."""
    wants = []      # type: List[str]
    for line in text.splitlines():
        key, sep, value = line.partition('=')
        if sep and key.strip() == 'Wants':
            for name in value.split():
                name = name.strip('"')
                if (_ROVER_SERVICE.match(name) and name != policy.SELF_UNIT
                        and name not in policy.UNSUPERVISED and name not in wants):
                    wants.append(name)
    return wants


def run_text(command, timeout):
    # type: (List[str], float) -> Tuple[Optional[int], str, str]
    """(exit code, stdout, stderr); the code is None when it could not be run
    or did not answer in time."""
    try:
        done = subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, timeout=timeout,
                              universal_newlines=True)
    except subprocess.TimeoutExpired:
        return None, '', 'no answer after %.0f s' % timeout
    except OSError as exc:
        return None, '', str(exc)
    return done.returncode, done.stdout, done.stderr


# ── files ────────────────────────────────────────────────────────────────
def ensure_dir(path, owner):
    # type: (str, str) -> None
    """The directory is shared with the components: in_container.sh writes its
    PID files there as the stack's user. Created by root it would lock them
    out, so it is handed to that user."""
    if os.path.isdir(path):
        return
    os.makedirs(path, 0o755, exist_ok=True)
    if os.geteuid() == 0 and owner:
        try:
            entry = pwd.getpwnam(owner)
            os.chown(path, entry.pw_uid, entry.pw_gid)
        except (KeyError, OSError) as exc:
            log('cannot hand %s to %s: %s' % (path, owner, exc))


def write_atomic(path, text):
    # type: (str, str) -> None
    """Readers see the old file or the new one, never half of one. The
    directory is writable by the stack's user and this may run as root, so a
    link planted at the temporary name is not followed."""
    tmp = path + '.tmp'
    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW
    try:
        fd = os.open(tmp, flags, 0o644)
    except OSError:
        os.unlink(tmp)
        fd = os.open(tmp, flags | os.O_EXCL, 0o644)
    try:
        os.fchmod(fd, 0o644)
        os.write(fd, text.encode('utf-8'))
    finally:
        os.close(fd)
    os.replace(tmp, path)


def remove(path):
    # type: (str) -> None
    try:
        os.unlink(path)
    except OSError:
        pass


def boot_id():
    # type: () -> str
    try:
        with open('/proc/sys/kernel/random/boot_id') as handle:
            return handle.read().strip()
    except OSError:
        return ''


# ── carrying out an action ───────────────────────────────────────────────
class Executor(object):
    """Runs the steps of one action without ever blocking the main loop: the
    state file has to be rewritten every 2 s also during a `systemctl stop`
    that takes a minute and during the T265's 20 s pause.

    A step that fails is logged and the next one still runs. Every step only
    moves forward (after a stop that did not answer, the start is still what
    is wanted), and stopping half-way would leave parts down.

    Never while armed also holds inside an action: while `hold` names a reason
    (armed, paused, ...) the command that runs goes on and a pause elapses,
    but the next command does not begin. The T265's start after its pause then
    waits until the rover is disarmed again, rather than re-enumerating the USB
    hub while it drives.
    """

    def __init__(self, systemctl, write=log, restart_feed=None):
        # type: (str, Callable[[str], None], Optional[Callable[[], None]]) -> None
        self._systemctl = systemctl
        self._log = write
        self._restart_feed = restart_feed
        self.action = None      # type: Optional[policy.Action]
        self._index = 0
        self._proc = None       # type: Optional[subprocess.Popen]
        self._deadline = None   # type: Optional[float]
        self._started = 0.0
        self._failed = []       # type: List[str]
        self._held = ''

    @property
    def busy(self):
        # type: () -> bool
        return self.action is not None

    def start(self, action, now):
        # type: (policy.Action, float) -> None
        self.action = action
        self._index = 0
        self._proc = None
        self._deadline = None
        self._started = now
        self._failed = []
        self._held = ''

    def poll(self, now, hold=''):
        # type: (float, str) -> Optional[Tuple[bool, str, float]]
        """Move on as far as possible. (ok, what failed, seconds) once the
        last step has run, else None. `hold`: why no further step may begin
        now; empty when they may."""
        while self.action is not None:
            steps = self.action.steps
            if self._index >= len(steps):
                self.action = None
                return (not self._failed, '; '.join(self._failed), now - self._started)
            step = steps[self._index]
            # A pause does nothing to the rover and still elapses; a command
            # does not begin while held.
            beginning = (self._proc is None and self._deadline is None
                         and step.kind != 'wait')
            if beginning and hold:
                if self._held != hold:
                    self._held = hold
                    self._log('%s: %s: holding "%s" and the steps after it'
                              % (self.action.part, hold, step.text()))
                return None
            if beginning and self._held:
                self._log('%s: going on with "%s"' % (self.action.part, step.text()))
                self._held = ''
            if step.kind == 'wait':
                if self._deadline is None:
                    self._deadline = now + step.seconds
                if now < self._deadline:
                    return None
            elif step.kind == 'feed':
                if self._restart_feed is not None:
                    self._restart_feed()
            elif self._proc is None:
                try:
                    self._proc = subprocess.Popen(
                        [self._systemctl] + list(step.args), stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
                except OSError as exc:
                    self._fail(step, 'cannot run it: %s' % exc)
                else:
                    self._deadline = now + step.seconds
                    return None
            else:
                code = self._proc.poll()
                if code is None and now < (self._deadline or 0.0):
                    return None
                if code is None:
                    # Only the client: the job stays with systemd.
                    self._proc.kill()
                    self._fail(step, 'no answer after %.0f s' % step.seconds)
                error = self._reap()
                if code not in (None, 0):
                    self._fail(step, 'exit code %d%s' % (code, ': ' + error if error else ''))
            self._proc = None
            self._deadline = None
            self._index += 1
        return None

    def _reap(self):
        # type: () -> str
        """The finished client's error text, first line."""
        proc = self._proc
        if proc is None:
            return ''
        try:
            _, err = proc.communicate(timeout=2)
        except (subprocess.TimeoutExpired, OSError, ValueError):
            return ''
        lines = (err or b'').decode('utf-8', 'replace').strip().splitlines()
        return lines[0][:200] if lines else ''

    def _fail(self, step, why):
        # type: (policy.Step, str) -> None
        text = '%s (%s)' % (step.text(), why)
        self._failed.append(text)
        self._log('%s: step failed: %s' % (self.action.part if self.action else '?', text))

    def abort(self):
        # type: () -> None
        """The supervisor is stopping. What has not run is left undone and
        named, so the journal says in which state the stack was left."""
        if self.action is None:
            return
        if self._proc is not None:
            if self._proc.poll() is None:
                self._proc.kill()       # cut short: still "not done" below
            else:
                self._index += 1        # it had finished
            self._reap()
        left = [s.text() for s in self.action.steps[self._index:]]
        self._log('%s: stopped during "%s"; not done: %s'
                  % (self.action.part, self.action.text, '; '.join(left) or 'nothing'))
        self.action = None
        self._proc = None


# ── the health feed ──────────────────────────────────────────────────────
class Feed(object):
    """health_feed.py in the container and its lines.

    `command` is the `docker compose exec` client; ending that client does not
    end the process in the container (see unit_exec.sh), so `stop_command`
    (unit_stop.sh) does that, through the PID file in_container.sh wrote.
    """

    def __init__(self, command, stop_command, pidfile, write=log, marker='health_feed.py'):
        # type: (List[str], List[str], str, Callable[[str], None], str) -> None
        self._command = command
        self._stop_command = stop_command
        self._pidfile = pidfile
        self._log = write
        self._marker = marker
        self.proc = None        # type: Optional[subprocess.Popen]
        self.latest = None      # type: Optional[policy.Snapshot]
        self._buffer = b''
        self._eof = False
        self._started = 0.0
        self._last_line = None  # type: Optional[float]
        self._next_start = 0.0
        self._failures = 0
        self._notes = 0

    def fileno(self):
        # type: () -> Optional[int]
        """The descriptor to wait on, or None. After end-of-file it would
        read as ready for ever, so it is not offered any more."""
        if self.proc is None or self.proc.stdout is None or self._eof:
            return None
        return self.proc.stdout.fileno()

    def service(self, now):
        # type: (float) -> None
        """Start it; start it again, after a growing pause, when it ended or
        went quiet."""
        if self.proc is not None:
            code = self.proc.poll()
            if code is not None:
                self._ended(now, 'ended with exit code %d' % code)
            elif now - max(self._started, self._last_line or 0.0) > FEED_QUIET_S:
                self._ended(now, 'printed nothing for %.0f s' % FEED_QUIET_S)
        if self.proc is None and now >= self._next_start:
            self._start(now)

    def _start(self, now):
        # type: (float) -> None
        self._stop_inside()     # one left over by a supervisor that was killed
        try:
            # Its own session: a Ctrl-C in a terminal goes to the supervisor
            # only, which then stops the feed in order.
            self.proc = subprocess.Popen(self._command, stdin=subprocess.DEVNULL,
                                         stdout=subprocess.PIPE, start_new_session=True)
        except OSError as exc:
            self._log('health feed: cannot start (%s)' % exc)
            self._retry_later(now)
            return
        os.set_blocking(self.proc.stdout.fileno(), False)
        self._buffer = b''
        self._eof = False
        self._started = now
        self._last_line = None
        self._notes = 0
        self._log('health feed: started (%s)' % ' '.join(self._command))

    def _retry_later(self, now):
        # type: (float) -> None
        pause = FEED_RETRY_S[min(self._failures, len(FEED_RETRY_S) - 1)]
        self._failures += 1
        self._next_start = now + pause
        self._log('health feed: next start in %.0f s; until then only the unit states '
                  'are watched' % pause)

    def _ended(self, now, why):
        # type: (float, str) -> None
        self._log('health feed: %s' % why)
        self.stop()
        self._retry_later(now)

    def pump(self, now):
        # type: (float) -> None
        """Take in what the feed has printed."""
        fd = self.fileno()
        if fd is None:
            return
        while True:
            try:
                chunk = os.read(fd, 65536)
            except BlockingIOError:
                break
            except OSError:
                break
            if not chunk:
                self._eof = True    # closed: service() sees the exit code next
                break
            self._buffer += chunk
            if len(chunk) < 65536:
                break
        if len(self._buffer) > 1 << 20:
            self._buffer = b''      # not lines
        while b'\n' in self._buffer:
            raw, self._buffer = self._buffer.split(b'\n', 1)
            self._line(raw.decode('utf-8', 'replace').strip(), now)

    def _line(self, text, now):
        # type: (str, float) -> None
        if not text:
            return
        self._last_line = now
        if text.startswith('{'):
            try:
                data = json.loads(text)
            except ValueError:
                data = None
            if isinstance(data, dict):
                self.latest = policy.Snapshot(now, data)
                self._failures = 0
                return
        # in_container.sh's start line, or something unexpected.
        if self._notes < FEED_NOTES:
            self._notes += 1
            self._log('health feed: %s' % text[:300])

    def stop(self):
        # type: () -> None
        self._stop_inside()
        proc, self.proc = self.proc, None
        self._buffer = b''
        if proc is None:
            return
        if proc.poll() is None:
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(proc.pid, sig)
                except OSError:
                    break
                try:
                    proc.wait(timeout=5)
                    break
                except subprocess.TimeoutExpired:
                    continue
        if proc.stdout is not None:
            proc.stdout.close()

    def restart(self, now):
        # type: (float) -> None
        self._log('health feed: restarting it')
        self.stop()
        self._failures = 0
        self._next_start = now

    def _stop_inside(self):
        # type: () -> None
        """End the feed process in the container through its PID file, but
        only if that PID still is the feed: after a crash the number may
        belong to something else by now."""
        try:
            with open(self._pidfile) as handle:
                pid = int(handle.read().strip())
        except (OSError, ValueError):
            return
        try:
            with open('/proc/%d/cmdline' % pid, 'rb') as handle:
                cmdline = handle.read().replace(b'\0', b' ').decode('utf-8', 'replace')
        except OSError:
            cmdline = ''
        if self._marker not in cmdline:
            if cmdline:
                self._log('health feed: %s names pid %d, which is not the feed: removing '
                          'the file only' % (self._pidfile, pid))
            remove(self._pidfile)
            return
        code, _, err = run_text(self._stop_command, 30.0)
        if code != 0:
            self._log('health feed: stopping it failed (%s)' % (err.strip() or code))


# ── the process ──────────────────────────────────────────────────────────
class Config(object):
    def __init__(self, mode, feed_user='', run_dir=RUN_DIR, systemctl='systemctl',
                 feed_command=None, feed_stop_command=None):
        # type: (str, str, str, str, Optional[List[str]], Optional[List[str]]) -> None
        self.mode = mode
        self.feed_user = feed_user
        self.run_dir = run_dir
        self.systemctl = systemctl
        self.state_file = os.path.join(run_dir, 'supervisor.state')
        self.history_file = os.path.join(run_dir, 'supervisor.history')
        self.pause_file = os.path.join(run_dir, 'supervisor.pause')
        self.lock_file = os.path.join(run_dir, 'supervisor.lock')
        self.feed_pidfile = os.path.join(run_dir, FEED_NAME + '.pid')
        # Root runs the feed and its stop as the stack's user: docker compose
        # and scripts/lib/dc.sh need that user's environment and files.
        as_user = []    # type: List[str]
        if os.geteuid() == 0 and feed_user and feed_user != 'root':
            as_user = [shutil.which('runuser') or '/sbin/runuser', '-u', feed_user, '--']
        self.feed_command = feed_command or as_user + [
            os.path.join(SCRIPT_DIR, 'unit_exec.sh'), FEED_NAME, '--',
            'python3', '-u', FEED_IN_CONTAINER, '--exit-with-pid', str(os.getpid())]
        self.feed_stop_command = feed_stop_command or as_user + [
            os.path.join(SCRIPT_DIR, 'unit_stop.sh'), FEED_NAME, '5']


class Supervisor(object):
    def __init__(self, config, clock=time.monotonic, wall=time.time, write=log, feed=None):
        # type: (Config, Callable[[], float], Callable[[], float], Callable[[str], None], Any) -> None
        self.config = config
        self._clock = clock
        self._wall = wall
        self._log = write
        self.stopping = False
        self.feed = feed if feed is not None else Feed(
            config.feed_command, config.feed_stop_command, config.feed_pidfile, write)
        self.executor = Executor(config.systemctl, write, self._restart_feed)
        self.policy = policy.Policy(mode=config.mode, history=self._load_history())
        self._hold = ''             # why the next step of a running action must wait
        self._wanted = []           # type: List[str]
        self._wanted_at = None      # type: Optional[float]
        self._units_trouble = ''
        self._state_body = ''
        self._state_at = None       # type: Optional[float]
        self._lock = None           # type: Optional[int]

    # ── history ──────────────────────────────────────────────────────────
    def _load_history(self):
        # type: () -> Optional[Dict[str, Any]]
        try:
            with open(self.config.history_file) as handle:
                stored = json.load(handle)
        except (OSError, ValueError):
            return None
        # The times are seconds since this boot: another boot, another clock.
        if not isinstance(stored, dict) or stored.get('boot_id') != boot_id():
            return None
        history = stored.get('history')
        if not isinstance(history, dict):
            return None
        if stored.get('mode') != self.config.mode:
            # A dry-run's tries were never made: they must not use up the
            # limits of an active run in the same boot (or the other way
            # round). What PX4 last said about arming is true in any mode.
            self._log('history of this boot is from mode %s, this run is %s: keeping only '
                      'the last known armed state (%s)'
                      % (stored.get('mode'), self.config.mode, history.get('armed')))
            return {'armed': history.get('armed')}
        attempts, gave_up = history.get('attempts'), history.get('gave_up')
        tries = dict((str(p), len(t)) for p, t in attempts.items()
                     if isinstance(t, list) and t) if isinstance(attempts, dict) else {}
        given = sorted(str(p) for p in gave_up) if isinstance(gave_up, dict) else []
        self._log('history of this boot: tries so far %s, gave up on %s, last known armed: %s'
                  % (tries or 'none', ', '.join(given) or 'nothing', history.get('armed')))
        return history

    def _save_history(self):
        # type: () -> None
        if not self.policy.dirty:
            return
        self.policy.dirty = False
        try:
            ensure_dir(self.config.run_dir, self.config.feed_user)
            write_atomic(self.config.history_file, json.dumps(
                {'boot_id': boot_id(), 'mode': self.config.mode,
                 'history': self.policy.history()}))
        except OSError as exc:
            self._log('cannot write %s: %s' % (self.config.history_file, exc))

    # ── inputs ───────────────────────────────────────────────────────────
    def _restart_feed(self):
        # type: () -> None
        self.feed.restart(self._clock())

    def _read_units(self, now):
        # type: (float) -> Tuple[Optional[Dict[str, policy.UnitState]], bool]
        """(states of the target's units, target active). The states are None
        when systemd did not answer: then nothing is known and nothing done."""
        trouble = ''
        if self._wanted_at is None or now - self._wanted_at >= WANTS_PERIOD_S:
            code, out, err = run_text(
                [self.config.systemctl, 'show', '-p', 'Wants', policy.TARGET], SHOW_TIMEOUT_S)
            if code == 0:
                wanted = parse_wants(out)
                if wanted != self._wanted:
                    self._log('%s wants %d rover units: %s'
                              % (policy.TARGET, len(wanted), ' '.join(wanted) or '-'))
                self._wanted = wanted
                self._wanted_at = now
            else:
                trouble = 'systemctl show -p Wants %s: %s' % (policy.TARGET, err.strip() or code)
        units = None    # type: Optional[Dict[str, policy.UnitState]]
        target_active = False
        if not trouble:
            code, out, err = run_text(
                [self.config.systemctl, 'show', '-p', SHOW_PROPERTIES, policy.TARGET]
                + self._wanted, SHOW_TIMEOUT_S)
            if code == 0:
                shown = parse_show(out)
                target = shown.pop(policy.TARGET, None)
                target_active = target is not None and target.active == 'active'
                units = dict((name, shown[name]) for name in self._wanted if name in shown)
            else:
                trouble = 'systemctl show: %s' % (err.strip() or code)
        if trouble != self._units_trouble:
            self._log(trouble or 'unit states can be read again')
            self._units_trouble = trouble
        return units, target_active

    # ── one decision ─────────────────────────────────────────────────────
    def _step_action(self, now):
        # type: (float) -> None
        result = self.executor.poll(now, self._hold)
        if result is not None:
            ok, detail, _ = result
            for line in self.policy.action_done(now, ok, detail):
                self._log(line)

    def tick(self, now):
        # type: (float) -> None
        self.feed.pump(now)
        self.feed.service(now)
        units, target_active = self._read_units(now)
        paused = os.path.exists(self.config.pause_file)
        decision = self.policy.decide(now, self.feed.latest, units,
                                      target_active=target_active,
                                      busy=self.executor.busy, paused=paused)
        for line in decision.logs:
            self._log(line)
        # What holds new actions also holds the next step of a running one,
        # decided on this second's health, not the last one's.
        self._hold = 'paused' if paused else decision.state.hold
        self._step_action(now)
        if decision.action is not None:
            self.executor.start(decision.action, now)
            self._step_action(now)      # the first step starts at once
        self._write_state(now, decision.state)
        self._save_history()

    def _write_state(self, now, state):
        # type: (float, policy.State) -> None
        body = policy.render_state(state, 0, self.config.mode)
        if (body == self._state_body and self._state_at is not None
                and now - self._state_at < STATE_PERIOD_S):
            return
        try:
            ensure_dir(self.config.run_dir, self.config.feed_user)
            write_atomic(self.config.state_file,
                         policy.render_state(state, int(self._wall()), self.config.mode))
        except OSError as exc:
            if self._state_at is None or self._state_body != 'error':
                self._log('cannot write %s: %s' % (self.config.state_file, exc))
            self._state_body = 'error'
            self._state_at = now
            return
        self._state_body = body
        self._state_at = now

    # ── life cycle ───────────────────────────────────────────────────────
    def take_lock(self):
        # type: () -> bool
        """Two supervisors would each spend the limits, and their feeds would
        share one PID file."""
        ensure_dir(self.config.run_dir, self.config.feed_user)
        # Read-only is enough for flock(), and works on a lock file that an
        # earlier run created as another user. The directory belongs to the
        # stack's user and this may run as root: a link there is not followed.
        self._lock = os.open(self.config.lock_file,
                             os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW, 0o644)
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            return False
        return True

    def run(self):
        # type: () -> int
        try:
            locked = self.take_lock()
        except OSError as exc:
            self._log('cannot open %s (%s): not starting' % (self.config.lock_file, exc))
            return 1
        if not locked:
            self._log('another supervisor holds %s: not starting a second one'
                      % self.config.lock_file)
            return 1
        signal.signal(signal.SIGTERM, self._on_signal)
        signal.signal(signal.SIGINT, self._on_signal)
        self._log('mode %s; pause file %s; feed as %s'
                  % (self.config.mode, self.config.pause_file,
                     self.config.feed_user or 'this user'))
        try:
            next_tick = self._clock()
            while not self.stopping:
                now = self._clock()
                if now >= next_tick:
                    self.tick(now)
                    next_tick = max(next_tick + TICK_S, now)
                elif self.executor.busy:
                    self._step_action(now)
                wait = max(0.0, next_tick - self._clock())
                if self.executor.busy:
                    wait = min(wait, BUSY_POLL_S)
                fd = self.feed.fileno()
                readable, _, _ = select.select([fd] if fd is not None else [], [], [], wait)
                if readable:
                    self.feed.pump(self._clock())
        finally:
            self.shutdown()
        return 0

    def _on_signal(self, signum, _frame):
        # type: (int, Any) -> None
        self.stopping = True

    def shutdown(self):
        # type: () -> None
        self._log('stopping')
        self.executor.abort()
        self.feed.stop()
        self._save_history()
        # Without the file rover_monitor reports "no supervisor" at once
        # rather than after it went stale.
        remove(self.config.state_file)


def idle(reason):
    # type: (str) -> int
    """ROVER_SUPERVISOR_MODE=off: stay up, so the unit is not restarted and
    `systemctl status` says why nothing is supervised."""
    log(reason)
    stop = []   # type: List[int]
    signal.signal(signal.SIGTERM, lambda signum, _frame: stop.append(signum))
    signal.signal(signal.SIGINT, lambda signum, _frame: stop.append(signum))
    while not stop:
        time.sleep(1.0)
    return 0


def cleanup(config):
    # type: (Config) -> int
    """ExecStopPost: what a supervisor that was killed could not do itself."""
    Feed(config.feed_command, config.feed_stop_command, config.feed_pidfile).stop()
    remove(config.state_file)
    return 0


def main(argv=None):
    # type: (Optional[List[str]]) -> int
    parser = argparse.ArgumentParser(
        description='Rover supervisor: restarts parts that failed or run without delivering.')
    parser.add_argument('--mode', default=os.environ.get('ROVER_SUPERVISOR_MODE', 'active'),
                        help='active | dry-run | off (default: $ROVER_SUPERVISOR_MODE, else active)')
    parser.add_argument('--feed-user', default='',
                        help="as root: the user the health feed runs as (the stack's user)")
    parser.add_argument('--run-dir', default=RUN_DIR, help=argparse.SUPPRESS)
    parser.add_argument('--cleanup', action='store_true',
                        help='stop a health feed left behind, remove the state file, exit')
    args = parser.parse_args(argv)

    mode = args.mode.strip().lower()
    if args.cleanup:
        return cleanup(Config('off', args.feed_user, args.run_dir))
    if mode == 'off':
        # A file left by an earlier run would say "watching" for 15 s more.
        remove(os.path.join(args.run_dir, 'supervisor.state'))
        return idle('ROVER_SUPERVISOR_MODE=off: nothing is supervised')
    if mode not in MODES:
        log("ROVER_SUPERVISOR_MODE='%s' is not one of %s: running as dry-run"
            % (args.mode, ', '.join(MODES)))
        mode = 'dry-run'
    if mode == 'active' and os.geteuid() != 0:
        log('not root, so systemctl start/stop would be refused: running as dry-run')
        mode = 'dry-run'
    if os.geteuid() == 0 and args.feed_user in ('', 'root'):
        # As root, docker compose and scripts/lib/dc.sh would use root's
        # settings and leave root-owned files in the checkout.
        log("as root, --feed-user must name the stack's user: not starting")
        return 2
    return Supervisor(Config(mode, args.feed_user, args.run_dir)).run()


if __name__ == '__main__':
    sys.exit(main())
