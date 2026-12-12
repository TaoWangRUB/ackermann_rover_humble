#!/usr/bin/env python3
"""The rover network service (rover-network.service): keeps the rover on a
known Wi-Fi network ("home") or offers its own network ("rover", an access
point on wlan0 itself, which replaces the station connection while it is up),
as the operator chose on the Control Center page, or by itself in `auto`.

    network_mode.py [--run-dir-owner USER]
    network_mode.py --cleanup       # ExecStopPost: remove the state file

This file is the process: once a second it reads what NetworkManager (nmcli),
the card (iw) and the neighbour table (ip) say, takes in a request from the
page, asks network_mode_policy.py, runs the one nmcli command it decides on
without blocking, writes the state file and logs one line per decision. Every
rule (when the rover network starts, when it is left, when a switch is taken
back) is in network_mode_policy.py, which has no I/O and is what the tests
cover. Design: openspec/changes/add-appliance-mode/design.md, D6.

Files:
    /etc/rover-network/mode     the operator's choice: auto | rover | home
                                (missing: auto). Written on every accepted
                                request and on a revert; by hand only while
                                the service is stopped.
    /etc/rover-network/pending  a switch that is not confirmed yet; after a
                                restart or a reboot it is watched again with
                                its full time, so it never sticks unconfirmed
In /dev/shm/rover_units (shared with the container, gone at a reboot):
    network.request   from rover_monitor (the page): id=, mode=, requested=;
                      taken and removed within a second
    network.state     for rover_monitor and rover-wifi-watchdog: key=value
                      lines, rewritten every 2 s, removed when the service stops
    vehicle.state     from rover_monitor: armed or not (rule 8, rule 5)

Settings, from the environment (/etc/default/rover-network, written by
scripts/install_rover_network.sh): ROVER_NET_IFACE (wlan0), ROVER_NET_PROFILE
(rover-ap), ROVER_NET_SSID (rover), and the timings of D6:
ROVER_NET_STATION_WAIT_S (60), ROVER_NET_CYCLE_S (300), ROVER_NET_IDLE_S
(120), ROVER_NET_PROBE_S (45), ROVER_NET_JOIN_WAIT_S (180),
ROVER_NET_LEAVE_WAIT_S (90).

Stopping it (SIGTERM) leaves the network as it is: a running rover network
stays up (a reboot must not cut off a phone in use, and the next start takes
over from there); only the state file goes, so rover_monitor and
rover-wifi-watchdog see at once that nobody manages the card. It never
restarts NetworkManager or the driver: that stays rover-wifi-watchdog's job.

Why root: scripts/systemd/rover-network.service.in.

Python 3.6 or later, standard library only: the host's own Python, which is
3.8 on the Xavier and 3.6 on a Jetson with L4T 32 (Ubuntu 18.04). So no
`from __future__ import annotations` and nothing the library got after 3.6.
"""

import sys

# Started as root from the user's checkout: a root-owned __pycache__ there
# could not be removed by the user (git clean and rsync --delete would fail).
sys.dont_write_bytecode = True

import argparse  # noqa: E402
import errno  # noqa: E402
import fcntl  # noqa: E402
import os  # noqa: E402
import pwd  # noqa: E402
import re  # noqa: E402
import signal  # noqa: E402
import stat  # noqa: E402
import subprocess  # noqa: E402
import tempfile  # noqa: E402
import time  # noqa: E402
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Set, Tuple  # noqa: E402

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
import network_mode_policy as policy  # noqa: E402

RUN_DIR = '/dev/shm/rover_units'
CONFIG_DIR = '/etc/rover-network'
# In root's /run, not in RUN_DIR: that one is writable by the stack's user.
LOCK_FILE = '/run/rover-network.lock'

TICK_S = 1.0              # one decision a second
BUSY_POLL_S = 0.2         # while a command runs, it is checked this often
STATE_PERIOD_S = 2.0      # the state file is rewritten at least this often
READ_TIMEOUT_S = 3.0      # one nmcli / iw / ip call that reads; a tick makes at most a few
PROFILES_PERIOD_S = 30.0  # the list of saved profiles is read again this often
PROFILES_FORCED_S = 5.0   # sooner when the active profile is not in it, but not sooner than this
DETAILS_PERIOD_S = 300.0  # and their SSIDs and modes
FILE_MAX_BYTES = 4096     # request and vehicle files are a few lines

# nmcli's exit codes (man nmcli).
NM_BAD_ARGS = 2
NM_NOT_RUNNING = 8
NM_NOT_FOUND = 10

DEVICE_FIELDS = 'GENERAL.STATE,GENERAL.CONNECTION,GENERAL.CON-UUID,IP4.ADDRESS'
DEVICE_FIELDS_MIN = 'GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS'
PROFILE_FIELDS = 'NAME,UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY'
PROFILE_FIELDS_MIN = 'NAME,UUID,TYPE,AUTOCONNECT'
WIFI_FIELDS = '802-11-wireless.ssid,802-11-wireless.mode'
WIFI_TYPES = ('802-11-wireless', 'wifi')


def log(text):
    # type: (str) -> None
    """One line to the journal. journald adds the time."""
    print('[network] %s' % text, flush=True)


# ── Reading NetworkManager, iw and ip ────────────────────────────────────
_TERMINAL = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')


def strip_terminal(text):
    # type: (str) -> str
    """nmcli --wait writes progress (ESC[2K, CR) even into a pipe."""
    return _TERMINAL.sub('', text).replace('\r', '')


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
    except (OSError, ValueError) as exc:
        return None, '', str(exc)
    return done.returncode, strip_terminal(done.stdout), strip_terminal(done.stderr)


def first_line(text, limit=200):
    # type: (str, int) -> str
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    return lines[0][:limit] if lines else ''


def split_terse(line):
    # type: (str) -> List[str]
    """The fields of one line of `nmcli -t`: ':' separates them, and nmcli
    writes ':' and '\\' inside a value as '\\:' and '\\\\'."""
    fields, current, i = [], [], 0     # type: List[str], List[str], int
    while i < len(line):
        char = line[i]
        if char == '\\' and i + 1 < len(line):
            current.append(line[i + 1])
            i += 2
            continue
        if char == ':':
            fields.append(''.join(current))
            current = []
        else:
            current.append(char)
        i += 1
    fields.append(''.join(current))
    return fields


def unescape_terse(value):
    # type: (str) -> str
    """'\\:' -> ':' and '\\\\' -> '\\', as nmcli -t writes them."""
    out, i = [], 0     # type: List[str], int
    while i < len(value):
        if value[i] == '\\' and i + 1 < len(value) and value[i + 1] in ':\\':
            out.append(value[i + 1])
            i += 2
        else:
            out.append(value[i])
            i += 1
    return ''.join(out)


def terse_pairs(text):
    # type: (str) -> Dict[str, str]
    """`nmcli -t -f A,B ... show`: one `FIELD:value` line per field (the
    field name has no ':'); for a list (IP4.ADDRESS[1], [2], ...) the first
    entry counts. An empty value may be printed as '--'."""
    pairs = {}  # type: Dict[str, str]
    for line in text.splitlines():
        key, sep, value = line.partition(':')
        if not sep:
            continue
        key = re.sub(r'\[\d+\]$', '', key.strip())
        if key not in pairs:
            value = unescape_terse(value).strip()
            pairs[key] = '' if value == '--' else value
    return pairs


_STATE_CODES = {10: 'unmanaged', 20: 'unavailable', 30: 'disconnected', 100: 'connected',
                110: 'deactivating', 120: 'failed'}


def device_state(text):
    # type: (str) -> str
    """GENERAL.STATE, e.g. '100 (connected)', as one of the policy's words.
    40 to 90 are the steps of connecting (prepare ... secondaries)."""
    match = re.match(r'\s*(\d+)', text)
    if match:
        code = int(match.group(1))
        if 40 <= code <= 90:
            return 'connecting'
        return _STATE_CODES.get(code, 'unknown')
    word = text.strip().lower()
    for name in ('connecting', 'connected', 'disconnected', 'deactivating', 'unavailable',
                 'unmanaged', 'failed'):
        if word.startswith(name):
            return name
    return 'unknown'


def parse_stations(text):
    # type: (str) -> List[str]
    """`iw dev IFACE station dump`: MAC addresses of the stations that are
    authorized (all of them if iw prints no `authorized:` line)."""
    stations = []   # type: List[List[Any]]
    for line in text.splitlines():
        if line.startswith('Station '):
            parts = line.split()
            stations.append([parts[1].lower() if len(parts) > 1 else '', None])
        elif stations and line.strip().startswith('authorized:'):
            stations[-1][1] = line.split(':', 1)[1].strip() == 'yes'
    return [mac for mac, authorized in stations if mac and authorized is not False]


def parse_neighbours(text):
    # type: (str) -> Set[str]
    """`ip -4 neigh show dev IFACE`: MAC addresses with a usable IPv4 entry,
    i.e. devices that got an address and talked to the rover."""
    macs = set()    # type: Set[str]
    for line in text.splitlines():
        parts = line.split()
        if 'lladdr' in parts and parts[-1] not in ('FAILED', 'INCOMPLETE'):
            index = parts.index('lladdr')
            if index + 1 < len(parts):
                macs.add(parts[index + 1].lower())
    return macs


class Profile(NamedTuple):
    name: str
    uuid: str
    autoconnect: bool
    priority: int


class Reader(object):
    """What NetworkManager, iw and ip say, as a policy.Net. Every call has a
    short timeout, and a NetworkManager that does not answer ends the tick's
    reading at once: the state file must keep coming."""

    def __init__(self, settings, nmcli='nmcli', iw='iw', ip='ip', write=log):
        # type: (policy.Settings, str, str, str, Callable[[str], None]) -> None
        self.settings = settings
        self._nmcli, self._iw, self._ip = nmcli, iw, ip
        self._log = write
        self._device_fields = DEVICE_FIELDS
        self._profile_fields = PROFILE_FIELDS
        self._list_extra = ['--rescan', 'no']
        self._profiles = None       # type: Optional[List[Profile]]
        self._profiles_at = None    # type: Optional[float]
        self._details = {}          # type: Dict[str, Tuple[str, str]]   # uuid: (ssid, mode)
        self._details_at = None     # type: Optional[float]
        self._trouble = {}          # type: Dict[str, str]

    # ── logging trouble once ─────────────────────────────────────────────
    def _note(self, kind, text):
        # type: (str, str) -> None
        if self._trouble.get(kind) != text:
            self._trouble[kind] = text
            self._log(text)

    def _clear(self, kind, text=''):
        # type: (str, str) -> None
        if self._trouble.pop(kind, None) is not None and text:
            self._log(text)

    def _nm(self, args):
        # type: (List[str]) -> Tuple[Optional[int], str, str]
        return run_text([self._nmcli] + args, READ_TIMEOUT_S)

    # ── one tick ─────────────────────────────────────────────────────────
    def read(self, now, want_networks=False):
        # type: (float, bool) -> policy.Net
        iface = self.settings.iface
        code, out, err = self._nm(['-t', '-f', self._device_fields, 'device', 'show', iface])
        if code == NM_BAD_ARGS and self._device_fields != DEVICE_FIELDS_MIN:
            # An nmcli without GENERAL.CON-UUID: the profile is found by its name.
            self._log('nmcli does not know %s (%s): reading %s'
                      % (self._device_fields, first_line(err), DEVICE_FIELDS_MIN))
            self._device_fields = DEVICE_FIELDS_MIN
            code, out, err = self._nm(['-t', '-f', self._device_fields, 'device', 'show', iface])
        if code not in (0, NM_NOT_FOUND):
            self._note('nm', 'nmcli device show %s: %s' % (
                iface, first_line(err) or ('exit code %s' % code if code is not None else 'no answer')))
            return self._net(nm=False)
        self._clear('nm', 'NetworkManager answers again')
        self._read_profiles(now)
        if code == NM_NOT_FOUND:
            return self._net(present=False, state='unknown')
        pairs = terse_pairs(out)
        state = device_state(pairs.get('GENERAL.STATE', ''))
        connection = pairs.get('GENERAL.CONNECTION', '')
        uuid = pairs.get('GENERAL.CON-UUID', '') or self._uuid_named(connection)
        if uuid and connection and not self._known_uuid(uuid):
            self._read_profiles(now, force=True)    # a profile added since the last read
        address = pairs.get('IP4.ADDRESS', '').split('/')[0]
        rover = self._rover()
        on_rover = bool(connection) and (uuid == rover.uuid if rover is not None and uuid
                                         else connection == self.settings.profile)
        rover_up = on_rover and state == 'connected'
        clients, reachable, clients_known = self._stations() if rover_up else (0, 0, True)
        radio = self._radio() if state == 'unavailable' else True   # type: Optional[bool]
        known = ()  # type: Tuple[policy.Known, ...]
        if want_networks and state == 'disconnected':
            known = self._networks(rover)
        ssid = self._detail(uuid)[0] if uuid else ''
        return self._net(state=state, connection=connection, rover=rover_up, ssid=ssid,
                         address=address, clients=clients, reachable=reachable,
                         clients_known=clients_known, radio=radio, known=known)

    def _net(self, **fields):
        # type: (Any) -> policy.Net
        """A Net with what is known about the rover network's profile; while
        NetworkManager is silent that is the last word it gave."""
        rover = self._rover()
        fields.setdefault('profile', rover is not None or self._profiles is None)
        fields.setdefault('profile_uuid', rover.uuid if rover is not None else '')
        ap_ssid = self._detail(rover.uuid)[0] if rover is not None else ''
        fields.setdefault('ap_ssid', ap_ssid or self.settings.ssid)
        return policy.Net(**fields)

    # ── saved profiles ───────────────────────────────────────────────────
    def _read_profiles(self, now, force=False):
        # type: (float, bool) -> None
        if self._profiles is not None and self._profiles_at is not None:
            age = now - self._profiles_at
            # Forced (an active profile not in the list) at most every 5 s.
            if age < (PROFILES_FORCED_S if force else PROFILES_PERIOD_S):
                return
        code, out, err = self._nm(['-t', '-f', self._profile_fields, 'connection', 'show'])
        if code == NM_BAD_ARGS and self._profile_fields != PROFILE_FIELDS_MIN:
            self._log('nmcli does not know %s (%s): reading %s, every priority 0'
                      % (self._profile_fields, first_line(err), PROFILE_FIELDS_MIN))
            self._profile_fields = PROFILE_FIELDS_MIN
            code, out, err = self._nm(['-t', '-f', self._profile_fields, 'connection', 'show'])
        self._profiles_at = now
        if code != 0:
            self._note('profiles', 'nmcli connection show: %s (keeping the last list)'
                       % (first_line(err) or code))
            return
        self._clear('profiles')
        profiles = []   # type: List[Profile]
        for line in out.splitlines():
            fields = split_terse(line)
            if len(fields) < 4 or fields[2] not in WIFI_TYPES or not fields[1]:
                continue
            priority = 0
            if len(fields) > 4 and re.match(r'^-?\d+$', fields[4].strip()):
                priority = int(fields[4])
            profiles.append(Profile(fields[0], fields[1], fields[3].strip() == 'yes', priority))
        uuids = set(p.uuid for p in profiles)
        if self._details_at is None or now - self._details_at >= DETAILS_PERIOD_S:
            self._details = {}      # SSIDs can change (a re-run of the installer)
            self._details_at = now
        for uuid in list(self._details):
            if uuid not in uuids:
                del self._details[uuid]
        self._profiles = profiles

    def _known_uuid(self, uuid):
        # type: (str) -> bool
        return any(p.uuid == uuid for p in self._profiles or ())

    def _uuid_named(self, name):
        # type: (str) -> str
        for profile in self._profiles or ():
            if profile.name == name:
                return profile.uuid
        return ''

    def _detail(self, uuid):
        # type: (str) -> Tuple[str, str]
        """(SSID, mode) of a Wi-Fi profile; ('', '') when not known."""
        if not uuid:
            return '', ''
        if uuid not in self._details:
            if not self._known_uuid(uuid):
                return '', ''
            code, out, err = self._nm(['-t', '-f', WIFI_FIELDS, 'connection', 'show', 'uuid', uuid])
            if code != 0:
                return '', ''
            pairs = terse_pairs(out)
            self._details[uuid] = (pairs.get('802-11-wireless.ssid', ''),
                                   pairs.get('802-11-wireless.mode', ''))
        return self._details[uuid]

    def _rover(self):
        # type: () -> Optional[Profile]
        """The rover network's profile: by its name, an access point profile
        (a station profile that happens to carry the name is not it)."""
        named = [p for p in self._profiles or () if p.name == self.settings.profile]
        for profile in named:
            if self._detail(profile.uuid)[1] in ('ap', ''):
                return profile
        return None

    # ── the card ─────────────────────────────────────────────────────────
    def _stations(self):
        # type: () -> Tuple[int, int, bool]
        """(devices joined, devices that also reached the rover, whether the
        joined devices could be read at all). Not read means "maybe someone
        is joined": the rover network is not taken down for a search then."""
        iface = self.settings.iface
        code, out, err = run_text([self._iw, 'dev', iface, 'station', 'dump'], READ_TIMEOUT_S)
        if code != 0:
            self._note('iw', 'iw dev %s station dump: %s (joined devices not known: no search '
                       'for known networks, no device counts as reached)'
                       % (iface, first_line(err) or ('exit code %s' % code if code is not None
                                                     else 'no answer')))
            return 0, 0, False
        self._clear('iw', 'iw dev %s station dump works again' % iface)
        macs = parse_stations(out)
        if not macs:
            return 0, 0, True
        code, out, err = run_text([self._ip, '-4', 'neigh', 'show', 'dev', iface], READ_TIMEOUT_S)
        if code != 0:
            self._note('ip', 'ip -4 neigh show dev %s: %s (no device counts as reached)'
                       % (iface, first_line(err) or code))
            return len(macs), 0, True
        self._clear('ip')
        neighbours = parse_neighbours(out)
        return len(macs), len([mac for mac in macs if mac in neighbours]), True

    def _radio(self):
        # type: () -> Optional[bool]
        code, out, _ = self._nm(['radio', 'wifi'])
        word = out.strip().lower() if code == 0 else ''
        if word == 'enabled':
            return True
        if word == 'disabled':
            return False
        return None

    def _networks(self, rover):
        # type: (Optional[Profile]) -> Tuple[policy.Known, ...]
        """Saved profiles with autoconnect whose network is in range, best
        first: autoconnect priority, then signal. Never the rover network."""
        iface = self.settings.iface
        args = ['-t', '-f', 'SSID,SIGNAL', 'device', 'wifi', 'list', 'ifname', iface]
        code, out, err = self._nm(args + self._list_extra)
        if code == NM_BAD_ARGS and self._list_extra:
            self._list_extra = []   # an nmcli without --rescan
            code, out, err = self._nm(args)
        if code != 0:
            self._note('list', 'nmcli device wifi list: %s' % (first_line(err) or code))
            return ()
        self._clear('list')
        visible = {}    # type: Dict[str, int]
        for line in out.splitlines():
            fields = split_terse(line)
            if len(fields) < 2 or not fields[0] or fields[0] == '--':
                continue
            try:
                strength = int(fields[1])
            except ValueError:
                strength = 0
            visible[fields[0]] = max(visible.get(fields[0], 0), strength)
        known = []  # type: List[policy.Known]
        for profile in self._profiles or ():
            if not profile.autoconnect or (rover is not None and profile.uuid == rover.uuid):
                continue
            ssid, mode = self._detail(profile.uuid)
            if mode == 'ap' or not ssid or ssid not in visible:
                continue
            known.append(policy.Known(profile.uuid, profile.name, ssid, profile.priority,
                                      visible[ssid]))
        known.sort(key=lambda k: (-k.priority, -k.signal, k.name))
        return tuple(known)


# ── Carrying out an action ───────────────────────────────────────────────
class Executor(object):
    """Runs one action's nmcli command without blocking the loop: the state
    file has to be rewritten every 2 s also while `nmcli --wait 30 connection
    up` waits. A command that does not finish in its time is given up: only
    the client is killed, NetworkManager finishes or drops what it was asked."""

    def __init__(self, nmcli='nmcli', write=log):
        # type: (str, Callable[[str], None]) -> None
        self._nmcli = nmcli
        self._log = write
        self.action = None          # type: Optional[policy.Action]
        self._proc = None           # type: Optional[subprocess.Popen]
        self._deadline = 0.0
        self._result = None         # type: Optional[Tuple[bool, str]]

    @property
    def busy(self):
        # type: () -> bool
        return self.action is not None

    def start(self, action, now):
        # type: (policy.Action, float) -> None
        self.action = action
        self._result = None
        self._deadline = now + action.timeout_s
        try:
            # stdout (nmcli's progress) is not needed; its errors are on stderr.
            self._proc = subprocess.Popen([self._nmcli] + list(action.args),
                                          stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                          stderr=subprocess.PIPE)
        except OSError as exc:
            self._proc = None
            self._result = (False, 'cannot run nmcli: %s' % exc)

    def poll(self, now):
        # type: (float) -> Optional[Tuple[bool, str]]
        """(ok, what went wrong) once the command has finished, else None."""
        if self.action is None:
            return None
        if self._result is None and self._proc is not None:
            code = self._proc.poll()
            if code is None and now < self._deadline:
                return None
            if code is None:
                self._proc.kill()
                self._reap()
                self._result = (False, 'no answer after %.0f s' % self.action.timeout_s)
            else:
                error = self._reap()
                self._result = (code == 0, '' if code == 0 else 'exit code %d%s'
                                % (code, ': ' + error if error else ''))
        result, self._result = self._result, None
        self.action = None
        self._proc = None
        return result

    def _reap(self):
        # type: () -> str
        proc = self._proc
        if proc is None:
            return ''
        try:
            _, err = proc.communicate(timeout=2)
        except (subprocess.TimeoutExpired, OSError, ValueError):
            return ''
        return first_line(strip_terminal((err or b'').decode('utf-8', 'replace')))

    def abort(self):
        # type: () -> None
        """The service is stopping: the client goes, what NetworkManager was
        asked to do it finishes by itself."""
        if self.action is None:
            return
        if self._proc is not None and self._proc.poll() is None:
            self._log('stopping: "%s" was still running; NetworkManager finishes it by itself'
                      % self.action.text())
            self._proc.kill()
            self._reap()
        self.action = None
        self._proc = None


# ── Files ────────────────────────────────────────────────────────────────
def ensure_dir(path, owner):
    # type: (str, str) -> None
    """The directory is shared with the container: rover_monitor (the
    stack's user) writes network.request and vehicle.state there. Created by
    root it would lock it out, so it is handed to that user."""
    if os.path.isdir(path):
        return
    os.makedirs(path, 0o755, exist_ok=True)
    if os.geteuid() == 0 and owner and owner != 'root':
        try:
            entry = pwd.getpwnam(owner)
            os.chown(path, entry.pw_uid, entry.pw_gid)
        except (KeyError, OSError) as exc:
            log('cannot hand %s to %s: %s' % (path, owner, exc))


def write_atomic(path, text):
    # type: (str, str) -> None
    """Readers see the old file or the new one, never half of one. The
    directory is writable by the stack's user and this runs as root: the
    temporary file gets a new random name, created exclusively, so nothing
    planted at a known name (a link, a FIFO, a directory) is ever opened.
    0644: rover_monitor (uid 1000) reads it."""
    directory, name = os.path.split(path)
    fd, tmp = tempfile.mkstemp(prefix='.%s.' % name, dir=directory or '.')
    try:
        try:
            os.fchmod(fd, 0o644)
            os.write(fd, text.encode('utf-8'))
        finally:
            os.close(fd)
        os.replace(tmp, path)
    except BaseException:
        remove(tmp)
        raise


def write_durable(path, text):
    # type: (str, str) -> None
    """As write_atomic, and on the disk before it returns: the rover is often
    switched off by cutting the power, and the mode must survive that."""
    tmp = path + '.tmp'
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o644)
    try:
        os.fchmod(fd, 0o644)
        os.write(fd, text.encode('utf-8'))
        os.fsync(fd)
    finally:
        os.close(fd)
    os.replace(tmp, path)
    fsync_dir(os.path.dirname(path))


def fsync_dir(path):
    # type: (str) -> None
    try:
        fd = os.open(path or '.', os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def remove(path):
    # type: (str) -> None
    try:
        os.unlink(path)
    except OSError:
        pass


def read_small(path):
    # type: (str) -> Tuple[Optional[str], str]
    """(text, why not). A missing file is (None, ''). Never follows a link and
    never waits on a FIFO: the directory is writable by the stack's user."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except OSError as exc:
        if exc.errno == errno.ENOENT:
            return None, ''
        if exc.errno == errno.ELOOP:
            return None, 'a symbolic link'
        return None, exc.strerror or str(exc)
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            return None, 'not a regular file'
        data = os.read(fd, FILE_MAX_BYTES + 1)
    except OSError as exc:
        return None, exc.strerror or str(exc)
    finally:
        os.close(fd)
    if len(data) > FILE_MAX_BYTES:
        return None, 'larger than %d bytes' % FILE_MAX_BYTES
    try:
        return data.decode('utf-8'), ''
    except UnicodeDecodeError:
        return None, 'not UTF-8 text'


class Store(object):
    """The operator's choice in /etc/rover-network."""

    def __init__(self, config_dir):
        # type: (str) -> None
        self.dir = config_dir
        self.mode_file = os.path.join(config_dir, 'mode')
        self.pending_file = os.path.join(config_dir, 'pending')

    def load(self):
        # type: () -> Tuple[str, Optional[policy.Pending], List[str]]
        """(mode, pending switch, lines for the journal)."""
        notes = []  # type: List[str]
        text, error = read_small(self.mode_file)
        mode = policy.parse_mode(text) if text is not None else None
        if text is None and not error:
            notes.append('%s does not exist: mode %s' % (self.mode_file, policy.DEFAULT_MODE))
        elif mode is None:
            notes.append('%s cannot be used (%s): mode %s'
                         % (self.mode_file, error or 'not auto, rover or home', policy.DEFAULT_MODE))
        mode = mode or policy.DEFAULT_MODE
        pending = None  # type: Optional[policy.Pending]
        text, error = read_small(self.pending_file)
        if text is not None or error:
            pending = policy.parse_pending(text or '')
            if pending is None or not policy.pending_fits(pending, mode):
                notes.append('%s does not fit mode %s (%s): removing it'
                             % (self.pending_file, mode, error or 'contents'))
                remove(self.pending_file)
                pending = None
        notes.append('mode %s (%s)%s' % (mode, self.mode_file, '' if pending is None else
                                        '; request %s not confirmed yet (%s, back to %s)'
                                        % (pending.id or '(no id)', pending.kind, pending.previous)))
        return mode, pending, notes

    def save(self, persist):
        # type: (policy.Persist) -> None
        if not os.path.isdir(self.dir):
            os.makedirs(self.dir, 0o755, exist_ok=True)
        if persist.pending is not None:
            # The watch first: a power cut between the two writes then leaves
            # a watch that does not fit the old mode, which load() drops,
            # rather than a new mode without its watch.
            write_durable(self.pending_file, policy.render_pending(persist.pending))
            write_durable(self.mode_file, persist.mode + '\n')
        else:
            write_durable(self.mode_file, persist.mode + '\n')
            if os.path.lexists(self.pending_file):
                remove(self.pending_file)
                fsync_dir(self.dir)


# ── The process ──────────────────────────────────────────────────────────
def settings_from_env(environ):
    # type: (Dict[str, str]) -> Tuple[policy.Settings, List[str]]
    """policy.Settings from ROVER_NET_*; a value that does not fit is
    replaced by its default, and said so."""
    notes = []      # type: List[str]
    defaults = policy.Settings()

    def text(name, default, pattern):
        # type: (str, str, str) -> str
        value = environ.get(name, '').strip()
        if not value:
            return default
        if not re.match(pattern, value):
            notes.append('%s=%r does not fit: using %s' % (name, value[:40], default))
            return default
        return value

    def seconds(name, default, low, high):
        # type: (str, float, float, float) -> float
        value = environ.get(name, '').strip()
        if not value:
            return default
        try:
            number = float(value)
        except ValueError:
            number = float('nan')
        if not low <= number <= high:
            notes.append('%s=%r: %g to %g s: using %g' % (name, value[:40], low, high, default))
            return default
        return number

    settings = policy.Settings(
        iface=text('ROVER_NET_IFACE', defaults.iface, r'^[A-Za-z0-9_.-]{1,15}$'),
        profile=text('ROVER_NET_PROFILE', defaults.profile, r'^[A-Za-z0-9_.-]{1,64}$'),
        ssid=text('ROVER_NET_SSID', defaults.ssid, r'^[ -~]{1,32}$'),
        station_wait_s=seconds('ROVER_NET_STATION_WAIT_S', defaults.station_wait_s, 10, 3600),
        cycle_s=seconds('ROVER_NET_CYCLE_S', defaults.cycle_s, 60, 86400),
        idle_s=seconds('ROVER_NET_IDLE_S', defaults.idle_s, 10, 86400),
        probe_s=seconds('ROVER_NET_PROBE_S', defaults.probe_s, 15, 600),
        join_wait_s=seconds('ROVER_NET_JOIN_WAIT_S', defaults.join_wait_s, 60, 3600),
        leave_wait_s=seconds('ROVER_NET_LEAVE_WAIT_S', defaults.leave_wait_s, 30, 3600),
    )
    return settings, notes


class Config(object):
    def __init__(self, settings=None, run_dir=RUN_DIR, config_dir=CONFIG_DIR,
                 lock_file=LOCK_FILE, owner='', nmcli='nmcli', iw='iw', ip='ip'):
        # type: (Optional[policy.Settings], str, str, str, str, str, str, str) -> None
        self.settings = settings or policy.Settings()
        self.run_dir = run_dir
        self.config_dir = config_dir
        self.lock_file = lock_file
        self.owner = owner
        self.nmcli, self.iw, self.ip = nmcli, iw, ip
        self.state_file = os.path.join(run_dir, 'network.state')
        self.request_file = os.path.join(run_dir, 'network.request')
        self.vehicle_file = os.path.join(run_dir, 'vehicle.state')


class Service(object):
    def __init__(self, config, clock=time.monotonic, wall=time.time, write=log):
        # type: (Config, Callable[[], float], Callable[[], float], Callable[[str], None]) -> None
        self.config = config
        self._clock = clock
        self._wall = wall
        self._log = write
        self.stopping = False
        self.store = Store(config.config_dir)
        mode, pending, notes = self.store.load()
        for line in notes:
            write(line)
        self.policy = policy.Policy(config.settings, mode, pending)
        self.reader = Reader(config.settings, config.nmcli, config.iw, config.ip, write)
        self.executor = Executor(config.nmcli, write)
        self._state_body = None     # type: Optional[str]
        self._state_at = None       # type: Optional[float]
        self._revert = (None, 0)    # type: Tuple[Optional[float], int]
        self._lock = None           # type: Optional[int]
        self._trouble = {}          # type: Dict[str, str]

    def _note(self, kind, text):
        # type: (str, str) -> None
        if self._trouble.get(kind) != text:
            self._trouble[kind] = text
            if text:
                self._log(text)

    # ── inputs ───────────────────────────────────────────────────────────
    def _take_request(self, wall):
        # type: (float) -> Optional[policy.Request]
        """Moved aside before it is read: a new request that rover_monitor
        renames into place meanwhile is the next one, not lost."""
        path = self.config.request_file
        taken = path + '.taken'
        try:
            os.rename(path, taken)
        except OSError as exc:
            if exc.errno != errno.ENOENT:
                self._note('take', 'cannot take %s: %s' % (path, exc.strerror or exc))
            return None
        self._note('take', '')
        text, error = read_small(taken)
        remove(taken)
        if text is None:
            return policy.Request(error='%s is %s' % (path, error or 'gone'))
        return policy.parse_request(text, wall)

    def _read_vehicle(self, wall):
        # type: (float) -> policy.Vehicle
        text, error = read_small(self.config.vehicle_file)
        self._note('vehicle', '%s: %s' % (self.config.vehicle_file, error) if error else '')
        if text is None:
            return policy.Vehicle()
        return policy.parse_vehicle(text, wall)

    # ── one decision ─────────────────────────────────────────────────────
    def _step(self, now):
        # type: (float) -> None
        result = self.executor.poll(now)
        if result is not None:
            ok, detail = result
            for line in self.policy.action_done(now, ok, detail):
                self._log(line)

    def tick(self, now):
        # type: (float) -> None
        self._step(now)
        wall = self._wall()
        request = self._take_request(wall)
        vehicle = self._read_vehicle(wall)
        net = self.reader.read(now, self.policy.wants_networks)
        decision = self.policy.decide(now, net, vehicle, request, busy=self.executor.busy)
        for line in decision.logs:
            self._log(line)
        if decision.persist is not None:
            try:
                self.store.save(decision.persist)
            except OSError as exc:
                self._log('cannot write %s: %s (the mode holds until the service stops)'
                          % (self.store.dir, exc))
        if decision.action is not None:
            self.executor.start(decision.action, now)
            self._step(now)     # nmcli that cannot even be started fails at once
        self._write_state(now, decision.state)

    def _write_state(self, now, state):
        # type: (float, policy.State) -> None
        deadline = state.revert_deadline
        if deadline is None:
            revert_at = 0
        elif self._revert[0] == deadline:
            revert_at = self._revert[1]     # the same moment, not a second of jitter
        else:
            revert_at = int(round(self._wall() + (deadline - now)))
            self._revert = (deadline, revert_at)
        body = policy.render_state(state, 0, revert_at)
        if (body == self._state_body and self._state_at is not None
                and now - self._state_at < STATE_PERIOD_S):
            return
        try:
            ensure_dir(self.config.run_dir, self.config.owner)
            write_atomic(self.config.state_file,
                         policy.render_state(state, int(self._wall()), revert_at))
        except OSError as exc:
            self._note('state', 'cannot write %s: %s' % (self.config.state_file, exc))
            self._state_body = None
            self._state_at = now
            return
        self._note('state', '')
        self._state_body = body
        self._state_at = now

    # ── life cycle ───────────────────────────────────────────────────────
    def take_lock(self):
        # type: () -> bool
        """Two services would fight over the card."""
        self._lock = os.open(self.config.lock_file, os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW,
                             0o644)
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
            self._log('another rover network service holds %s: not starting a second one'
                      % self.config.lock_file)
            return 1
        signal.signal(signal.SIGTERM, self._on_signal)
        signal.signal(signal.SIGINT, self._on_signal)
        s = self.config.settings
        self._log('mode %s; %s, profile %s ("%s"); rule 4 %.0f s, rule 5 %.0f/%.0f/%.0f s, '
                  'rule 6 %.0f s, rule 7 %.0f s; state %s'
                  % (self.policy.mode, s.iface, s.profile, s.ssid, s.station_wait_s, s.cycle_s,
                     s.idle_s, s.probe_s, s.join_wait_s, s.leave_wait_s, self.config.state_file))
        # At once, before NetworkManager is asked anything: rover_monitor
        # refuses the page's network commands while there is no fresh file.
        self._write_state(self._clock(), policy.State(
            mode=self.policy.mode, active='none', detail="The rover's Wi-Fi is being checked.",
            last_id=self.policy.last_id, rover_ssid=s.ssid))
        try:
            next_tick = self._clock()
            while not self.stopping:
                now = self._clock()
                if now >= next_tick:
                    self.tick(now)
                    next_tick = max(next_tick + TICK_S, now)
                elif self.executor.busy:
                    self._step(now)
                wait = max(0.0, next_tick - self._clock())
                if self.executor.busy:
                    wait = min(wait, BUSY_POLL_S)
                if not self.stopping:
                    time.sleep(wait)
        finally:
            self.shutdown()
        return 0

    def _on_signal(self, signum, _frame):
        # type: (int, Any) -> None
        self.stopping = True

    def shutdown(self):
        # type: () -> None
        self._log('stopping: the network is left as it is (mode %s)' % self.policy.mode)
        self.executor.abort()
        # Without the file rover_monitor reports "no network service" and
        # rover-wifi-watchdog watches the card again, at once rather than
        # after 15 s.
        remove(self.config.state_file)


def main(argv=None):
    # type: (Optional[List[str]]) -> int
    parser = argparse.ArgumentParser(
        description="Rover network service: home Wi-Fi or the rover's own network (design D6).")
    parser.add_argument('--run-dir-owner', default='',
                        help="as root: the stack's user, who must be able to write the run "
                             'directory if this creates it')
    parser.add_argument('--cleanup', action='store_true', help='remove the state file and exit')
    parser.add_argument('--run-dir', default=RUN_DIR, help=argparse.SUPPRESS)
    parser.add_argument('--config-dir', default=CONFIG_DIR, help=argparse.SUPPRESS)
    parser.add_argument('--lock-file', default=LOCK_FILE, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)

    settings, notes = settings_from_env(dict(os.environ))
    config = Config(settings, args.run_dir, args.config_dir, args.lock_file, args.run_dir_owner)
    if args.cleanup:
        remove(config.state_file)
        return 0
    for line in notes:
        log(line)
    if os.geteuid() != 0:
        log('not root: NetworkManager may refuse the commands, and %s cannot be written'
            % args.config_dir)
    return Service(config).run()


if __name__ == '__main__':
    sys.exit(main())
