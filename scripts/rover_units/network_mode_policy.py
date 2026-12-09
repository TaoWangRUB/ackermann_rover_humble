#!/usr/bin/env python3
"""Rules of the rover network service: whether the rover is on a known Wi-Fi
network ("home") or offers its own ("the rover network", an access point on
the same card, wlan0), when it switches by itself, and when a switch the
operator asked for is taken back.

Pure logic. No subprocess, no clock, no file: network_mode.py hands in the
time (seconds on a clock that never jumps), what NetworkManager and the card
say (Net), the vehicle file (Vehicle) and a request from the page (Request),
and gets back at most one nmcli command, the fields of the state file, what
/etc/rover-network must say and the lines for the journal. That is what lets
scripts/rover_units/tests run hours of rover time in a second.

    policy = Policy(Settings(), mode='auto', pending=None)
    d = policy.decide(now, net, vehicle, request)
    d.action     # Action: the one nmcli command to run now, or None
    d.state      # fields of the state file, see render_state()
    d.persist    # Persist: what /etc/rover-network must say now, or None
    d.logs       # lines for the journal, for a developer
    policy.action_done(now, ok, detail)     # when that command has finished
    policy.wants_networks                   # True: hand in the networks in range

The design is openspec/changes/add-appliance-mode/design.md, section D6:

  1  rover  The rover network is up; nothing else.
  2  home   The rover network is down; NetworkManager connects known networks.
  3  auto   Station connected: stay.
  4  auto   No station connection for 60 s: start the rover network.
  5  auto   On the rover network: at least 300 s after it came up, as soon as
            no device has been joined for 120 s and the rover is disarmed (a
            fresh vehicle file says so), stop it and look for known networks
            for 45 s; if none connects, start it again.
  6  After a request that starts the rover network: if no device reaches the
     rover through it within 180 s of it being up, back to the mode before
     the request (last_result=reverted).
  7  After a request that leaves the rover network: if no station connection
     comes within 90 s, back to the mode before the request, which starts the
     rover network again (reverted).
  8  A request while the vehicle file says armed is refused (refused).
  9  (rover-wifi-watchdog's: it stands down while the state says rover or
     switching.)

Rules 1 to 5 are the RULES table, first match wins; the engine below adds
what D6 leaves open, always on the side of a rover that can be reached:

- Leaving the rover network never relies on NetworkManager's autoconnect
  alone: a profile that the rover network replaced can be blocked from it
  ("manually disconnected"). The engine brings up the known networks in range
  itself (autoconnect priority, then signal), one after the other, and
  besides that lets NetworkManager's own autoconnect work. Never `nmcli
  device connect`: it picks the most recently used profile that is
  available, and an access point profile always is, so it would start the
  rover network again.
- Every leaving of the rover network is guarded, not only a request's (rule
  7): when the rover goes back to `home` after a request that did not work
  out (rule 6), or finds the rover network up in mode home, and no station
  connects within 90 s, the mode becomes auto and the rover network comes
  back. Mode home without a station is only ever what NetworkManager left
  after a station was lost; a switch never ends in it.
- Every timing counts from what was seen, not from what was asked: rule 6
  from the rover network being up, rule 7 from it being down.
- A request for `auto` while the rover is on its own network leaves it at
  once to look for known networks (rule 7 guards it): `auto` means "home Wi-Fi
  when possible", and that is what the operator expects when choosing it.
- "A device joined" (rule 5, the state file's `clients`) is an authorized
  station on the access point. "A device reaches the rover" (rule 6) is one
  of those that also has an IPv4 neighbour entry on wlan0, i.e. got an
  address and talked to the rover: a phone that is joined but got no address
  must not make the rover network stick. When the joined devices cannot be
  read (iw failed), rule 5 does not search.
- A request is answered by its watch until confirmed (rule 6: a device
  reaches the rover; rule 7: a station connects). A new request during a
  watch keeps the watch's way back (the last mode that worked). The watch is
  persisted with the mode (Persist.pending), so a service restart or a reboot
  in between starts it again with its full time: an unconfirmed switch never
  sticks. A request is carried out only on a card NetworkManager can use
  (what is up is known then); it waits up to 60 s for that, then fails.
- When the rover network fails to start: after a request, at once back to the
  mode before it (failed); otherwise again after 10 s, 60 s, then every 900 s,
  and in between NetworkManager is free to connect a known network. A
  NetworkManager restart or a driver reload starts over; a card that is only
  "unavailable" for a moment does not.
- Rule 5 needs "disarmed" in a fresh vehicle file: stale or missing counts as
  armed for leaving the rover network. Armed while it looks for known
  networks brings the rover network back at once (the page carries E-STOP).
  armed=1 counts also with px4_connected=0 (the last known state), and so
  does a flight controller that went silent after its last word "armed".
  Rule 8 refuses on a fresh file that says armed, on a stale one whose last
  fresh word was armed, and a request that would leave the rover network
  whenever the file is stale or missing. A watch resumed after a restart is
  not a request and carries on.
- A connection attempt still running when the 45 s of rule 5 are over gets
  30 s more; when rule 4 is due while NetworkManager is connecting, it gets
  60 s more. Attempts that would outlast a watch are shortened (--wait) or
  not started, so a revert comes on time.
- A request without `requested`, or whose `requested` is more than 60 s old
  or more than 60 s in the future, is stale or bogus and not carried out
  (failed).

Python 3.6 or later, standard library only: the host's own Python, which is
3.8 on the Xavier and 3.6 on a Jetson with L4T 32 (Ubuntu 18.04). So no
`from __future__ import annotations` and nothing the library got after 3.6.
"""

from typing import Callable, Dict, List, NamedTuple, Optional, Tuple

# ── Thresholds ───────────────────────────────────────────────────────────
MODES = ('auto', 'rover', 'home')
DEFAULT_MODE = 'auto'

VEHICLE_FRESH_S = 5.0       # D6: vehicle.state is stale after 5 s
REQUEST_MAX_AGE_S = 60.0    # older, or further in the future: stale or bogus, not carried out
ID_MAX_BYTES = 128          # a request id is one line of at most this many bytes
START_RETRY_S = (10.0, 60.0, 900.0)   # pause after the 1st, 2nd, 3rd+ failed start
START_SETTLE_S = 10.0       # nmcli said "started": the rover network must show within this
STOP_RETRY_S = 10.0         # after a stop nmcli reported as failed, before the next one
PROBE_GRACE_S = 30.0        # rule 5: a connection attempt in progress at the end may finish
STATION_WAIT_EXTRA_S = 60.0  # rule 4: NetworkManager connecting when it is due gets this long
SCAN_SETTLE_S = 3.0         # after the rover network went down, before trying known networks
RESCAN_EVERY_S = 10.0       # while no known network is in range
CONNECT_MIN_LEFT_S = 20.0   # no new attempt with less time than this left before a deadline
CONNECT_RETRY_S = 20.0      # a known network whose attempt failed is tried again after this
REQUEST_HOLD_S = 60.0       # a request waits this long for a card that can be used
HELP_S = 90.0               # leaving without a deadline: help this long, then NetworkManager
                            # and rover-wifi-watchdog carry on
NOTE_S = 120.0              # the outcome of a request stays in `detail` this long
MAX_TICK_GAP_S = 10.0       # a longer gap between two decisions: timers start again
SUMMARY_PERIOD_S = 600.0
FIRST_SUMMARY_S = 60.0

WAIT_START_S = 30           # nmcli --wait for bringing the rover network up
WAIT_STOP_S = 15
WAIT_CONNECT_S = 30         # at most; less when a deadline is closer
COMMAND_MARGIN_S = 15.0     # nmcli gets its --wait plus this, then the client is killed
CONNECT_MARGIN_S = 5.0      # the same for a connection attempt, which a deadline may follow
RESCAN_TIMEOUT_S = 15.0


class Settings(NamedTuple):
    """Names and timings; network_mode.py fills them from
    /etc/default/rover-network (ROVER_NET_*)."""
    iface: str = 'wlan0'
    profile: str = 'rover-ap'       # NetworkManager profile of the rover network
    ssid: str = 'rover'             # what it offers, until its profile says otherwise
    station_wait_s: float = 60.0    # rule 4
    cycle_s: float = 300.0          # rule 5
    idle_s: float = 120.0           # rule 5
    probe_s: float = 45.0           # rule 5
    join_wait_s: float = 180.0      # rule 6
    leave_wait_s: float = 90.0      # rule 7


# ── What one tick knows ──────────────────────────────────────────────────
class Known(NamedTuple):
    """A saved Wi-Fi profile whose network is in range."""
    uuid: str
    name: str
    ssid: str
    priority: int = 0       # connection.autoconnect-priority
    signal: int = 0         # 0..100, the strongest access point of that SSID


class Net(NamedTuple):
    """What NetworkManager, iw and the neighbour table say about the card."""
    nm: bool = True                 # NetworkManager answers
    present: bool = True            # the Wi-Fi device exists (gone during a driver reload)
    state: str = 'disconnected'     # connected | connecting | disconnected | deactivating |
                                    # failed | unavailable | unmanaged | unknown
    connection: str = ''            # name of the connection active on the device
    rover: bool = False             # connected, and that connection is the rover network
    ssid: str = ''                  # SSID of that connection
    address: str = ''               # IPv4 address of the device
    clients: int = 0                # devices joined to the rover network (authorized)
    reachable: int = 0              # of those, devices with an address that talked to the rover
    clients_known: bool = True      # False: the joined devices could not be read (iw failed)
    radio: Optional[bool] = True    # Wi-Fi switched on in NetworkManager; None: not known
    profile: bool = True            # the rover network's profile exists
    profile_uuid: str = ''
    ap_ssid: str = ''               # SSID of the rover network (from its profile)
    known: Tuple[Known, ...] = ()   # known networks in range, best first; only when wanted


class Vehicle(NamedTuple):
    """/dev/shm/rover_units/vehicle.state, written by rover_monitor."""
    age: Optional[float] = None     # seconds since it was written; None: no file
    armed: Optional[bool] = None
    px4: Optional[bool] = None      # px4_connected


class Request(NamedTuple):
    """/dev/shm/rover_units/network.request, written by rover_monitor."""
    id: str = ''
    mode: str = ''
    age: Optional[float] = None     # seconds since `requested`; None: not given
    error: str = ''                 # why it cannot be carried out; empty when it can


# ── What comes out ───────────────────────────────────────────────────────
class Action(NamedTuple):
    """One nmcli command. kind: start | stop | connect | rescan."""
    kind: str
    args: Tuple[str, ...]
    timeout_s: float
    why: str = ''                   # for the developer
    after: str = ''                 # stop: the phase once it is down (leaving | probing)
    target: str = ''                # connect: the profile's name
    quiet: bool = False             # not worth a journal line (a repeated rescan)

    def text(self):
        # type: () -> str
        return 'nmcli ' + ' '.join(self.args)


class Pending(NamedTuple):
    """A switch that is not confirmed yet (its watch)."""
    kind: str                       # start (rule 6) | leave (rule 7)
    previous: str                   # the mode to go back to
    id: str = ''
    guard: bool = False             # not a request's: leaving into mode home (answers no request)


class Persist(NamedTuple):
    """What /etc/rover-network must say: the mode, and the watch if any."""
    mode: str
    pending: Optional[Pending] = None


class State(NamedTuple):
    """The fields of the state file (see render_state)."""
    mode: str = DEFAULT_MODE
    active: str = 'none'            # home | rover | switching | none
    ssid: str = ''
    address: str = ''
    clients: int = 0
    detail: str = ''
    revert_deadline: Optional[float] = None     # on the caller's clock; None: no revert due
    last_id: str = ''
    last_result: str = ''           # '' | ok | reverted | failed | refused
    rover_ssid: str = ''            # the rover network's SSID, also while it is off


class Decision(NamedTuple):
    action: Optional[Action]
    state: State
    persist: Optional[Persist]
    logs: List[str]


# ── The rules table ──────────────────────────────────────────────────────
class View(object):
    """One tick's inputs and the policy's timers behind plain questions."""

    def __init__(self, policy, now, net, vehicle):
        # type: (Policy, float, Net, Vehicle) -> None
        self.policy = policy
        self.s = policy.settings
        self.now = now
        self.net = net
        self.vehicle = vehicle
        # Only a card NetworkManager can use is worth a command.
        self.usable = (net.nm and net.present and net.radio is not False
                       and net.state not in ('unavailable', 'unmanaged', 'unknown'))
        self.station = (self.usable and net.state == 'connected' and not net.rover
                        and bool(net.connection))
        self.connecting = net.state == 'connecting'
        age = vehicle.age
        self.vehicle_fresh = age is not None and -VEHICLE_FRESH_S <= age <= VEHICLE_FRESH_S

    @property
    def was_armed(self):
        # type: () -> bool
        """The flight controller went silent after its last word "armed"."""
        return self.vehicle.px4 is False and self.policy.px4_armed is True

    @property
    def armed(self):
        # type: () -> bool
        """Armed, or may be: rule 8 refuses requests then. A stale file says
        nothing new; its last fresh word counts (armed when rover_monitor
        went silent: still armed)."""
        if self.vehicle_fresh:
            return self.vehicle.armed is True or self.was_armed
        return self.policy.vehicle_armed is True

    @property
    def disarmed(self):
        # type: () -> bool
        """Known to be disarmed, from a fresh file: what rule 5 needs."""
        return self.vehicle_fresh and self.vehicle.armed is False and not self.was_armed

    @property
    def rover_up_for(self):
        # type: () -> float
        since = self.policy.rover_since
        return 0.0 if since is None else self.now - since

    @property
    def idle_for(self):
        # type: () -> float
        """How long no device has been joined to the rover network."""
        since = self.policy.idle_since
        return 0.0 if since is None else self.now - since

    @property
    def lost_for(self):
        # type: () -> Optional[float]
        """How long the card has had no station connection (and no rover network)."""
        since = self.policy.lost_since
        return None if since is None else self.now - since


def always(v):
    # type: (View) -> bool
    return True


def rover_up(v):
    # type: (View) -> bool
    return v.net.rover


def station_connected(v):
    # type: (View) -> bool
    return v.station


def search_due(v):
    # type: (View) -> bool
    return (v.net.rover and v.policy.watch is None and v.rover_up_for >= v.s.cycle_s
            and v.net.clients_known and v.net.clients == 0 and v.idle_for >= v.s.idle_s
            and v.disarmed)


def station_lost_long(v):
    # type: (View) -> bool
    lost = v.lost_for
    if lost is None or lost < v.s.station_wait_s:
        return False
    watch = v.policy.watch
    if watch is not None and watch.kind == 'leave':
        return False    # a request to leave the rover network has its own 90 s (rule 7)
    # NetworkManager connecting a known network right now: let it finish, a while.
    return not v.connecting or lost >= v.s.station_wait_s + STATION_WAIT_EXTRA_S


class Rule(NamedTuple):
    """A steady-state rule of D6. outcome: stay | start (the rover network) |
    leave (stop it, then help a station connect) | search (rule 5)."""
    number: str
    modes: Tuple[str, ...]
    applies: Callable[[View], bool]
    outcome: str
    what: str


RULES = (
    Rule('1', ('rover',), rover_up, 'stay', 'the rover network is up'),
    Rule('1', ('rover',), always, 'start', 'the rover network is not up'),
    Rule('2', ('home',), rover_up, 'leave', 'the rover network is up'),
    Rule('2', ('home',), always, 'stay', 'NetworkManager connects known networks'),
    Rule('3', ('auto',), station_connected, 'stay', 'connected to a known network'),
    Rule('5', ('auto',), search_due, 'search',
         'no device joined for a while, disarmed: looking for known networks'),
    Rule('5', ('auto',), rover_up, 'stay', 'on the rover network'),
    Rule('4', ('auto',), station_lost_long, 'start', 'no station connection'),
    Rule('4', ('auto',), always, 'stay', 'no station connection, waiting for a known network'),
)


# ── Files (pure parsing and rendering) ───────────────────────────────────
def clean(text, limit=300):
    # type: (str, int) -> str
    """One line of printable text for the key=value files."""
    out = ''.join(c if c.isprintable() else ' ' for c in str(text))
    return ' '.join(out.split())[:limit]


def clean_id(text):
    # type: (str) -> str
    """A request id as the state file repeats it: unchanged, so that the page
    can match it, as long as it is one printable line of at most 128 bytes."""
    lines = str(text).strip().splitlines()
    out = ''.join(c for c in (lines[0] if lines else '') if c.isprintable()).strip()
    while len(out.encode('utf-8')) > ID_MAX_BYTES:
        out = out[:-1]
    return out


def key_values(text):
    # type: (str) -> Dict[str, str]
    """`key=value` lines; blank lines and # comments are skipped, the first
    occurrence of a key wins."""
    fields = {}     # type: Dict[str, str]
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        key, sep, value = line.partition('=')
        if sep and key.strip() not in fields:
            fields[key.strip()] = value.strip()
    return fields


def _flag01(value):
    # type: (Optional[str]) -> Optional[bool]
    value = (value or '').strip().lower()
    if value in ('1', 'true', 'yes'):
        return True
    if value in ('0', 'false', 'no'):
        return False
    return None


def _epoch(value):
    # type: (Optional[str]) -> Optional[float]
    try:
        number = float((value or '').strip())
    except ValueError:
        return None
    if number != number or number in (float('inf'), float('-inf')) or number < 0:
        return None
    return number


def parse_request(text, wall):
    # type: (str, float) -> Request
    """The request file as rover_monitor writes it (D6):

        id=<cmd_id>
        mode=rover
        requested=<epoch s>
    """
    fields = key_values(text)
    rid = clean_id(fields.get('id', ''))
    if not fields:
        return Request(rid, error='no key=value lines')
    mode = fields.get('mode', '').strip().lower()
    if not mode:
        return Request(rid, error='no mode')
    if mode not in MODES:
        return Request(rid, clean(mode, 32), error='unknown mode "%s"' % clean(mode, 32))
    # Without a time it may be from before a restart, hours ago: stale or bogus.
    when = _epoch(fields.get('requested'))
    if when is None:
        return Request(rid, mode, error='requested=%s is not a time'
                       % clean(fields.get('requested', '(missing)'), 32))
    return Request(rid, mode, wall - when)


def parse_vehicle(text, wall):
    # type: (str, float) -> Vehicle
    """The vehicle file (D6): updated=<epoch s>, armed=0|1, px4_connected=0|1."""
    fields = key_values(text)
    updated = _epoch(fields.get('updated'))
    if updated is None:
        return Vehicle()
    return Vehicle(wall - updated, _flag01(fields.get('armed')),
                   _flag01(fields.get('px4_connected')))


def parse_mode(text):
    # type: (str) -> Optional[str]
    """/etc/rover-network/mode: the mode word (`mode=` in front is accepted)."""
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        if line.startswith('mode='):
            line = line[len('mode='):].strip()
        word = line.lower()
        return word if word in MODES else None
    return None


def pending_fits(pending, mode):
    # type: (Pending, str) -> bool
    """A watch only makes sense for the mode it answers for."""
    if pending.previous not in MODES:
        return False
    if pending.kind == 'start':
        return mode == 'rover'
    if pending.kind == 'leave':
        return mode in ('home', 'auto')
    return False


def parse_pending(text):
    # type: (str) -> Optional[Pending]
    fields = key_values(text)
    kind, previous = fields.get('kind', ''), fields.get('previous', '')
    if kind not in ('start', 'leave') or previous not in MODES:
        return None
    return Pending(kind, previous, clean_id(fields.get('id', '')),
                   _flag01(fields.get('guard')) is True)


def render_pending(pending):
    # type: (Pending) -> str
    return ('# A switch that is not confirmed yet (scripts/rover_units/network_mode.py).\n'
            '# The service starts its watch again from here after a restart or a reboot.\n'
            'kind=%s\nprevious=%s\nid=%s\n%s' % (pending.kind, pending.previous, pending.id,
                                                'guard=1\n' if pending.guard else ''))


def render_state(state, updated, revert_at=0):
    # type: (State, int, int) -> str
    """The text of /dev/shm/rover_units/network.state (design.md D6).

    Always the same keys in the same order; an empty value means "none".
    `updated` and `revert_at` are wall-clock seconds (revert_at 0: none):
    rover_monitor takes a file older than 15 s for "no network service" (and
    drops it when mode or active is not one it knows), and
    rover-wifi-watchdog stands down while a fresh one says rover or switching.
    `rover_ssid` is an addition to D6: the network to join, named on the page
    before a switch.
    """
    mode = state.mode if state.mode in MODES else DEFAULT_MODE
    active = state.active if state.active in ('home', 'rover', 'switching', 'none') else 'none'
    lines = [
        'updated=%d' % updated,
        'mode=%s' % mode,
        'active=%s' % active,
        'ssid=%s' % clean(state.ssid, 64),
        'address=%s' % clean(state.address, 64),
        'clients=%d' % state.clients,
        'detail=%s' % clean(state.detail),
        'revert_at=%d' % revert_at,
        'last_id=%s' % clean_id(state.last_id),
        'last_result=%s' % state.last_result,
        'rover_ssid=%s' % clean(state.rover_ssid, 64),
    ]
    return '\n'.join(lines) + '\n'


# ── Plain words for the operator ─────────────────────────────────────────
def _duration(seconds):
    # type: (float) -> str
    if seconds >= 120 and seconds % 60 == 0:
        return '%d minutes' % (seconds // 60)
    return '%d seconds' % seconds


def _devices(count):
    # type: (int) -> str
    if count == 0:
        return 'no device joined'
    return '1 device joined' if count == 1 else '%d devices joined' % count


_MODE_WORDS = {'auto': 'automatic mode', 'rover': 'its own network', 'home': 'the home Wi-Fi'}


# ── The engine ───────────────────────────────────────────────────────────
class _Watch(object):
    """The watch of a switch (rules 6 and 7) until it is confirmed or reverted.
    A guard watches a leaving into mode home that answers no request: its
    outcome does not touch last_id / last_result."""
    __slots__ = ('kind', 'previous', 'id', 'deadline', 'seen', 'failed', 'guard')

    def __init__(self, kind, previous, rid, deadline, guard=False):
        # type: (str, str, str, Optional[float], bool) -> None
        self.kind = kind            # start | leave
        self.previous = previous    # the mode to go back to
        self.id = rid
        self.deadline = deadline    # None: set at the next decision (a resumed watch)
        self.seen = False           # the rover network was seen up (start) or down (leave)
        self.failed = False         # revert at once, as failed
        self.guard = guard

    def pending(self):
        # type: () -> Pending
        return Pending(self.kind, self.previous, self.id, self.guard)


class Policy(object):
    def __init__(self, settings=None, mode=DEFAULT_MODE, pending=None, rules=RULES):
        # type: (Optional[Settings], str, Optional[Pending], Tuple[Rule, ...]) -> None
        self.settings = settings or Settings()
        self.rules = rules
        self.mode = mode if mode in MODES else DEFAULT_MODE
        self.watch = None           # type: Optional[_Watch]
        self.last_id = ''
        self.last_result = ''
        if pending is not None and pending_fits(pending, self.mode):
            # Not confirmed before the restart: watched again, with its full time.
            self.watch = _Watch(pending.kind, pending.previous, pending.id, None, pending.guard)
            if not pending.guard:
                self.last_id = pending.id
        self.phase = 'idle'         # idle | starting | leaving | searching
        self.phase_since = 0.0
        self.tried = {}             # type: Dict[str, float]   # profile uuid: last attempt
        self.rescanned_at = None    # type: Optional[float]
        self.note = ''              # the outcome of the last request, in plain words
        self.note_until = 0.0
        self.request = None         # type: Optional[Request]
        self.request_at = 0.0       # when it came in
        self._request_held = False  # "waits for the card" logged
        self.current = None         # type: Optional[Action]
        self.failures = 0           # failed starts of the rover network in a row
        self.next_start = 0.0
        self.next_stop = 0.0
        self.lost_since = None      # type: Optional[float]
        self.rover_since = None     # type: Optional[float]
        self.idle_since = None      # type: Optional[float]
        self.px4_armed = None       # type: Optional[bool]   # PX4's last word while connected
        self.vehicle_armed = None   # type: Optional[bool]   # the last fresh vehicle file's verdict
        self.usable = None          # type: Optional[bool]
        self._nm_seen = None        # type: Optional[bool]
        self._present_seen = None   # type: Optional[bool]
        self._rule = None           # type: Optional[Rule]
        self._persist = None        # type: Optional[Persist]
        self._last_tick = None      # type: Optional[float]
        self._next_summary = None   # type: Optional[float]
        self._why_not = ''

    @property
    def wants_networks(self):
        # type: () -> bool
        """Reading the networks in range costs a call; only while looking."""
        return self.phase in ('leaving', 'searching')

    # ── one tick ─────────────────────────────────────────────────────────
    def decide(self, now, net, vehicle=None, request=None, busy=False):
        # type: (float, Net, Optional[Vehicle], Optional[Request], bool) -> Decision
        """`busy`: the caller is still carrying out the last action."""
        logs = []   # type: List[str]
        v = View(self, now, net, vehicle or Vehicle())
        self._observe(v, logs)
        if request is not None:
            if self.request is not None:
                logs.append('request %s replaced by request %s before it was carried out'
                            % (self.request.id or '(no id)', request.id or '(no id)'))
            self.request = request
            self.request_at = now
            self._request_held = False
            # The state file names it at once; its outcome follows.
            self.last_id = request.id
            self.last_result = ''
        action = None   # type: Optional[Action]
        if not busy and self.current is None:
            if self.request is not None:
                action = self._take_or_hold(v, logs)
            if action is None:
                action = self._check_watch(v, logs)
            if action is None and v.usable:
                action = self._phase(v, logs)
            if action is None and v.usable and self.phase == 'idle':
                action = self._steady(v, logs)
        if action is not None:
            self.current = action
            if not action.quiet:
                logs.append('%s -> %s' % (action.why, action.text()))
        if self._next_summary is None:
            self._next_summary = now + FIRST_SUMMARY_S
        elif now >= self._next_summary:
            self._next_summary = now + SUMMARY_PERIOD_S
            logs.append(self._summary(v))
        state = self._state(v, busy or self.current is not None)
        persist, self._persist = self._persist, None
        return Decision(action, state, persist, logs)

    def action_done(self, now, ok=True, detail=''):
        # type: (float, bool, str) -> List[str]
        """The last action's nmcli command has finished (ok: exit code 0)."""
        action, self.current = self.current, None
        if action is None:
            return []
        logs = []   # type: List[str]
        if action.kind == 'start':
            if ok:
                self._enter('starting', now)
            else:
                self._start_failed(now, detail or 'nmcli failed', logs)
        elif action.kind == 'stop':
            if not ok:
                # Mostly "not an active connection": it is down already. What
                # the next tick sees decides (see _phase).
                logs.append('stopping the rover network: nmcli failed (%s); going on with what '
                            'NetworkManager shows' % (detail or 'no detail'))
                self.next_stop = now + STOP_RETRY_S
            self._enter(action.after or 'leaving', now)
        elif action.kind == 'connect':
            what = action.target
            if ok:
                logs.append('%s: connection activated' % what)
            else:
                logs.append('%s: connecting failed (%s)' % (what, detail or 'nmcli failed'))
        return logs

    # ── inputs ───────────────────────────────────────────────────────────
    def _observe(self, v, logs):
        # type: (View, List[str]) -> None
        now, net = v.now, v.net
        if self._last_tick is not None and now - self._last_tick > MAX_TICK_GAP_S:
            logs.append('no decision for %.0f s: the timers start again' % (now - self._last_tick))
            self.lost_since = None
            self.idle_since = None
        self._last_tick = now
        # A NetworkManager that was restarted, or a card that came back (a
        # driver reload), starts with a clean slate: the next start of the
        # rover network is not held back by failures of the old one. A card
        # that was only "unavailable" for a moment does not: a firmware that
        # stumbles at every start must not get one every few seconds.
        if (self._nm_seen is False and net.nm) or (self._present_seen is False and net.present):
            self.failures = 0
            self.next_start = 0.0
        self._nm_seen = net.nm
        self._present_seen = net.present if net.nm else self._present_seen
        if v.usable != self.usable:
            if self.usable is not None or not v.usable:
                logs.append(self._usable_text(v))
            if v.usable:
                self.lost_since = None      # NetworkManager gets its full time again
            if self.phase != 'idle':
                self._enter('idle', now)
            self.usable = v.usable
        if v.vehicle_fresh:
            if v.vehicle.px4 is True and v.vehicle.armed is not None:
                self.px4_armed = v.vehicle.armed
            self.vehicle_armed = v.armed
        if v.usable and net.rover:
            if self.rover_since is None:
                self.rover_since = now
                self.idle_since = now
            if net.clients > 0 or not net.clients_known:
                self.idle_since = None      # joined, or maybe: not idle
            elif self.idle_since is None:
                self.idle_since = now
        else:
            self.rover_since = None
            self.idle_since = None
        if v.usable and not net.rover and not v.station:
            if self.lost_since is None:
                self.lost_since = now
        else:
            self.lost_since = None

    def _usable_text(self, v):
        # type: (View) -> str
        net, iface = v.net, self.settings.iface
        if v.usable:
            return '%s is usable again (%s): the timers start from now' % (iface, net.state)
        if not net.nm:
            return 'NetworkManager does not answer: doing nothing until it does'
        if not net.present:
            return '%s is not there (driver reload?): doing nothing until it is back' % iface
        if net.radio is False:
            return 'Wi-Fi is switched off in NetworkManager: leaving %s alone' % iface
        return '%s is %s: doing nothing until it can be used' % (iface, net.state)

    # ── requests (rule 8, and the start of rules 6 and 7) ────────────────
    def _take_or_hold(self, v, logs):
        # type: (View, List[str]) -> Optional[Action]
        """Only a card NetworkManager can use tells what is up: a request
        judged without that (NetworkManager restarting, nmcli too slow for a
        tick) could take the rover network for down and skip its guard."""
        req = self.request
        if v.usable or req.error:
            self.request = None
            return self._take(v, req, logs)
        if v.now - self.request_at >= REQUEST_HOLD_S:
            self.request = None
            return self._answer(v, req, 'failed', 'request %s: %s could not be used for %.0f s: '
                                'not carried out' % (req.id or '(no id)', self.settings.iface,
                                                     v.now - self.request_at),
                                "Not switched: the rover's Wi-Fi was not ready.", logs)
        if not self._request_held:
            self._request_held = True
            logs.append('request %s waits until %s can be used' % (req.id or '(no id)',
                                                                   self.settings.iface))
        return None

    def _take(self, v, req, logs):
        # type: (View, Request, List[str]) -> Optional[Action]
        rid = req.id or '(no id)'
        if req.error:
            return self._answer(v, req, 'failed', 'request %s: %s: not carried out' % (rid, req.error),
                                'The last network request was not valid.', logs)
        if req.age is not None and abs(req.age) > REQUEST_MAX_AGE_S:
            return self._answer(v, req, 'failed',
                                'request %s: written %.0f s ago (clock jump or a late start): '
                                'not carried out' % (rid, req.age),
                                'The last network request came too late.', logs)
        if v.armed:
            return self._answer(v, req, 'refused',
                                'request %s for %s refused: the vehicle file says armed'
                                % (rid, req.mode),
                                'Not switched: the rover is armed. Disarm it first.', logs)
        new, old = req.mode, self.mode
        up = v.net.rover
        # On the rover side: its network is up, coming up, or down for a search.
        rover_side = up or self.phase in ('starting', 'searching')
        if new != 'rover' and rover_side and not v.vehicle_fresh:
            # Leaving cuts off the devices on the rover network, the page's
            # E-STOP with them: not without knowing that the rover is disarmed.
            return self._answer(v, req, 'refused',
                                'request %s for %s refused: leaving the rover network needs a fresh '
                                'vehicle file (%s)' % (rid, new, 'stale' if v.vehicle.age is not None
                                                       else 'none'),
                                'Not switched: the rover cannot tell whether it is armed.', logs)
        previous = self.watch.previous if self.watch is not None else old
        # The operator's word: no waiting for the pauses after failures.
        self.failures = 0
        self.next_start = 0.0
        self.next_stop = 0.0
        if new == 'rover':
            if up:
                self.mode = 'rover'
                w = self.watch
                if w is not None and w.kind == 'start':
                    logs.append('request %s: mode %s -> rover; already on the rover network, still '
                                'waiting for a device (request %s)' % (rid, old, w.id))
                    self.last_id, self.last_result = req.id, ''
                    self._persist_now()
                    return None
                self.watch = None
                return self._answer(v, req, 'ok', 'request %s: mode %s -> rover; already on the '
                                    'rover network' % (rid, old), '', logs, persist=True)
            # Only a NetworkManager that answers can tell that the profile is missing.
            if v.net.nm and not v.net.profile:
                return self._answer(v, req, 'failed',
                                    'request %s for rover: the profile %s does not exist '
                                    '(scripts/install_rover_network.sh)' % (rid, self.settings.profile),
                                    "Not switched: the rover's own network is not set up.", logs)
            self.mode = 'rover'
            # Down for a search or still starting counts as starting it: it
            # has to show that a device can reach the rover through it.
            self.watch = _Watch('start', previous, req.id, v.now + self.settings.join_wait_s)
            self.last_id, self.last_result = req.id, ''
            self._persist_now()
            logs.append('request %s: mode %s -> rover (persisted); back to %s unless a device '
                        'reaches the rover within %.0f s of the rover network being up'
                        % (rid, old, previous, self.settings.join_wait_s))
            if self.phase == 'starting':
                return None     # its start is on the way
            self._enter('idle', v.now)
            if v.usable:
                return self._start(v, 'request %s' % rid)
            return None
        # home or auto
        self.mode = new
        if rover_side:
            self.watch = _Watch('leave', previous, req.id, v.now + self.settings.leave_wait_s)
            self.last_id, self.last_result = req.id, ''
            self._persist_now()
            logs.append('request %s: mode %s -> %s (persisted), leaving the rover network; back to '
                        '%s with the rover network unless a station connects within %.0f s'
                        % (rid, old, new, previous, self.settings.leave_wait_s))
            if self.phase == 'searching':
                self.phase = 'leaving'      # it is down already; the search goes on
                return None
            if v.usable:
                return self._stop(v, 'leaving', 'request %s' % rid)
            return None
        w = self.watch
        if w is not None and w.kind == 'leave' and not v.station:
            # Still on the way to a station: the watch keeps guarding it, and
            # now answers this request.
            logs.append('request %s: mode %s -> %s (persisted); still waiting for a station, back '
                        'to %s otherwise' % (rid, old, new, w.previous))
            self.last_id, self.last_result = req.id, ''
            w.id, w.guard = req.id, False
            self._persist_now()
            return None
        self.watch = None
        return self._answer(v, req, 'ok', 'request %s: mode %s -> %s (persisted); nothing to switch'
                            % (rid, old, new), '', logs, persist=True)

    def _answer(self, v, req, result, log, note, logs, persist=False):
        # type: (View, Request, str, str, str, List[str], bool) -> None
        self.last_id, self.last_result = req.id, result
        self._note(v.now, note)
        logs.append(log)
        if persist:
            self._persist_now()
        return None

    def _note(self, now, text):
        # type: (float, str) -> None
        self.note = text
        self.note_until = now + NOTE_S if text else 0.0

    def _persist_now(self):
        # type: () -> None
        self._persist = Persist(self.mode, self.watch.pending() if self.watch is not None else None)

    # ── watches (rules 6 and 7) ──────────────────────────────────────────
    def _check_watch(self, v, logs):
        # type: (View, List[str]) -> Optional[Action]
        w = self.watch
        if w is None:
            return None
        s = self.settings
        if w.deadline is None:
            w.deadline = v.now + (s.join_wait_s if w.kind == 'start' else s.leave_wait_s)
            logs.append('%s (%s, back to %s; not confirmed before this start): watching it again '
                        'for %.0f s' % (self._watch_name(w), w.kind, w.previous,
                                        w.deadline - v.now))
            if w.kind == 'leave' and v.usable:
                # Carry on with the leaving the restart interrupted.
                if v.net.rover:
                    return self._stop(v, 'leaving', 'request %s (resumed)' % (w.id or '(no id)'))
                if not v.station:
                    self._enter('leaving', v.now)
        if not w.failed:
            if w.kind == 'start' and v.net.rover:
                if not w.seen:
                    w.seen = True
                    w.deadline = max(w.deadline, v.now + s.join_wait_s)
                if v.net.reachable > 0:
                    return self._confirm(v, 'a device reached the rover over the rover network '
                                            '(%d joined)' % v.net.clients, logs)
            elif w.kind == 'leave':
                if v.station:
                    return self._confirm(v, 'connected to %s' % (v.net.ssid or v.net.connection),
                                         logs)
                if not w.seen and v.usable and not v.net.rover and self.phase != 'starting':
                    w.seen = True
                    w.deadline = max(w.deadline, v.now + s.leave_wait_s)
            if v.now < w.deadline:
                return None
        return self._revert(v, logs)

    @staticmethod
    def _watch_name(w):
        # type: (_Watch) -> str
        return 'mode home (guarded leaving)' if w.guard else 'request %s' % (w.id or '(no id)')

    def _confirm(self, v, why, logs):
        # type: (View, str, List[str]) -> None
        w = self.watch
        self.watch = None
        if not w.guard:
            self.last_id, self.last_result = w.id, 'ok'
            self._note(v.now, '')
        self._persist_now()
        logs.append('%s confirmed: %s; mode %s stays' % (self._watch_name(w), why, self.mode))
        return None

    def _guard_home(self, v):
        # type: (View) -> None
        """Mode home after leaving the rover network, without a request that
        answers for it: if no station connects in time, auto (rover network on)."""
        self.watch = _Watch('leave', 'auto', '', v.now + self.settings.leave_wait_s, guard=True)

    def _revert(self, v, logs):
        # type: (View, List[str]) -> Optional[Action]
        w = self.watch
        self.watch = None
        old = self.mode
        self.mode = w.previous
        result = 'failed' if w.failed else 'reverted'
        if not w.guard:
            self.last_id, self.last_result = w.id, result
        self.failures = 0
        self.next_start = 0.0
        self.next_stop = 0.0
        name = self._watch_name(w)
        if w.kind == 'start':
            if w.failed:
                why = 'the rover network did not start'
                note = "The rover's own network did not start, so the rover switched back."
            else:
                why = 'no device reached the rover within %.0f s' % self.settings.join_wait_s
                note = "No device joined the rover's own network, so the rover switched back."
            self._note(v.now, note)
            if self.mode == 'home':
                self._guard_home(v)
            self._persist_now()
            logs.append('%s %s: %s; mode %s -> %s (persisted)%s'
                        % (name, result, why, old, self.mode, '; back to auto with the rover network '
                           'unless a station connects within %.0f s' % self.settings.leave_wait_s
                           if self.watch is not None else ''))
            if self.mode == 'rover':
                return None
            if v.usable and (v.net.rover or self.phase == 'starting'):
                return self._stop(v, 'leaving', '%s %s' % (name, result))
            if v.usable:
                self._enter('leaving', v.now)
            return None
        if w.failed:
            why = 'the rover network could not be stopped'
            note = 'The rover could not switch, so it stays as it was.'
        else:
            why = 'no station connection within %.0f s' % self.settings.leave_wait_s
            note = "No known Wi-Fi network connected, so the rover's own network is back on."
            if w.guard:
                note = ("No known Wi-Fi network connected, so the rover's own network is back on "
                        "(automatic mode).")
        self._note(v.now, note)
        if self.mode == 'home':
            # Only after a chain of requests: never home without a station.
            self._guard_home(v)
        self._persist_now()
        logs.append('%s %s: %s; mode %s -> %s (persisted)' % (name, result, why, old, self.mode))
        if self.mode == 'home':
            return None
        self._enter('idle', v.now)
        if v.usable and not v.net.rover:
            return self._start(v, '%s %s' % (name, result))
        return None

    # ── phases: a switch in progress ─────────────────────────────────────
    def _enter(self, phase, now):
        # type: (str, float) -> None
        self.phase = phase
        self.phase_since = now
        if phase in ('leaving', 'searching'):
            self.tried = {}
            self.rescanned_at = None

    def _phase(self, v, logs):
        # type: (View, List[str]) -> Optional[Action]
        s, now, net = self.settings, v.now, v.net
        elapsed = now - self.phase_since
        if self.phase == 'starting':
            if net.rover:
                logs.append('the rover network "%s" is up (%s, %s)'
                            % (net.ap_ssid or s.ssid, s.iface, net.address or 'no address yet'))
                self.failures = 0
                self._enter('idle', now)
            elif elapsed >= START_SETTLE_S:
                self._start_failed(now, 'nmcli reported it started, but it is not up after %.0f s'
                                   % START_SETTLE_S, logs)
                if self.watch is not None and self.watch.failed:
                    return self._revert(v, logs)    # now, before rule 1 tries again
            return None
        if self.phase not in ('leaving', 'searching'):
            return None
        if v.station:
            logs.append('connected to %s (%s), %.0f s after the rover network went down'
                        % (net.ssid or net.connection, net.address or 'no address yet', elapsed))
            self._enter('idle', now)
            return None
        if net.rover:
            self._enter('idle', now)
            if self.watch is not None and self.watch.kind == 'leave':
                # The stop did not take: the switch cannot be carried out.
                # Reverted now, before the rules of the new mode act on it.
                logs.append('the rover network is still up after stopping it')
                self.watch.failed = True
                return self._revert(v, logs)
            logs.append('the rover network is up again while looking for known networks')
            return None
        if self.phase == 'searching':
            if v.armed:
                logs.append('armed while looking for known networks: the rover network comes back '
                            'now (the page carries E-STOP)')
                self._enter('idle', now)
                return self._start(v, 'rule 5: armed')
            if elapsed >= s.probe_s + PROBE_GRACE_S or (elapsed >= s.probe_s and not v.connecting):
                logs.append('rule 5: no known network connected within %.0f s' % elapsed)
                self._enter('idle', now)
                return self._start(v, 'rule 5: no known network')
        elif self.watch is None:
            # Leaving with no request to answer for.
            if self.mode == 'rover':
                self._enter('idle', now)
                return None
            if self.mode == 'auto' and elapsed >= s.station_wait_s:
                self._enter('idle', now)    # rule 4 from here
                return None
            if self.mode == 'home' and elapsed >= HELP_S:
                logs.append('mode home: no station connection %.0f s after leaving the rover '
                            'network; NetworkManager and rover-wifi-watchdog carry on' % elapsed)
                self._enter('idle', now)
                return None
        return self._help(v)

    def _time_left(self, v):
        # type: (View) -> float
        if self.phase == 'searching':
            return self.settings.probe_s - (v.now - self.phase_since)
        if self.watch is not None and self.watch.deadline is not None:
            return self.watch.deadline - v.now
        return float('inf')

    def _help(self, v):
        # type: (View) -> Optional[Action]
        """Bring a known network up ourselves: NetworkManager's autoconnect may
        hold back the profile the rover network replaced. Each in turn, best
        first; one that failed again after CONNECT_RETRY_S."""
        if v.net.state != 'disconnected':
            return None     # NetworkManager is connecting or tearing down: not in its way
        elapsed = v.now - self.phase_since
        if self.rescanned_at is None:
            self.rescanned_at = v.now
            return self._rescan(v, quiet=False)
        if elapsed < SCAN_SETTLE_S:
            return None
        left = self._time_left(v)
        if left >= CONNECT_MIN_LEFT_S:
            for known in v.net.known:
                tried = self.tried.get(known.uuid)
                if tried is None or v.now - tried >= CONNECT_RETRY_S:
                    self.tried[known.uuid] = v.now
                    return self._connect(v, known, left)
        if v.now - self.rescanned_at >= RESCAN_EVERY_S:
            self.rescanned_at = v.now
            return self._rescan(v, quiet=True)
        return None

    # ── the steady state (rules 1 to 5) ──────────────────────────────────
    def _steady(self, v, logs):
        # type: (View, List[str]) -> Optional[Action]
        rule = None     # type: Optional[Rule]
        for rule in self.rules:
            if self.mode in rule.modes and rule.applies(v):
                break
        else:
            return None
        if rule is not self._rule:
            self._rule = rule
            if rule.outcome == 'stay':
                logs.append('rule %s (%s): %s%s' % (rule.number, self.mode, rule.what,
                                                    self._context(v)))
        if rule.outcome == 'start':
            return self._start_if_allowed(v, 'rule %s (%s): %s%s'
                                          % (rule.number, self.mode, rule.what, self._context(v)),
                                          logs)
        if rule.outcome in ('leave', 'search') and v.now < self.next_stop:
            return None
        if rule.outcome == 'leave':
            guarded = ''
            if self.watch is None:
                # Not a request's leaving (one is guarded by its own watch):
                # mode home must still never end with nothing.
                self._guard_home(v)
                self._persist_now()
                guarded = ('; back to auto with the rover network unless a station connects '
                           'within %.0f s' % self.settings.leave_wait_s)
            return self._stop(v, 'leaving', 'rule %s (%s): %s%s' % (rule.number, self.mode,
                                                                    rule.what, guarded))
        if rule.outcome == 'search':
            return self._stop(v, 'searching', 'rule 5 (auto): no device joined for %.0f s, up for '
                              '%.0f s, disarmed: looking for known networks for %.0f s'
                              % (v.idle_for, v.rover_up_for, self.settings.probe_s))
        return None

    def _context(self, v):
        # type: (View) -> str
        net = v.net
        if net.rover:
            return ' ("%s", %s)' % (net.ap_ssid or self.settings.ssid, _devices(net.clients))
        if v.station:
            return ' (%s, %s)' % (net.ssid or net.connection, net.address or 'no address')
        lost = v.lost_for
        return ' (%s %s%s)' % (self.settings.iface, net.state,
                               ', %.0f s' % lost if lost is not None else '')

    def _start_if_allowed(self, v, why, logs):
        # type: (View, str, List[str]) -> Optional[Action]
        if not v.net.profile:
            self._why_not_once('the profile %s does not exist: the rover network cannot start '
                               '(scripts/install_rover_network.sh)' % self.settings.profile, logs)
            return None
        if v.now < self.next_start:
            return None
        self._why_not = ''
        return self._start(v, why)

    def _why_not_once(self, text, logs):
        # type: (str, List[str]) -> None
        if text != self._why_not:
            self._why_not = text
            logs.append(text)

    def _start_failed(self, now, detail, logs):
        # type: (float, str, List[str]) -> None
        self.failures += 1
        pause = START_RETRY_S[min(self.failures, len(START_RETRY_S)) - 1]
        self.next_start = now + pause
        self._enter('idle', now)
        w = self.watch
        if w is not None and w.kind == 'start':
            logs.append('starting the rover network failed (%s)' % detail)
            w.failed = True
            w.deadline = now
            return
        logs.append('starting the rover network failed (%s): %d in a row, next try in %.0f s; '
                    'until then NetworkManager may connect a known network'
                    % (detail, self.failures, pause))

    # ── actions ──────────────────────────────────────────────────────────
    def _profile_ref(self, net):
        # type: (Net) -> Tuple[str, ...]
        if net.profile_uuid:
            return ('uuid', net.profile_uuid)
        return ('id', self.settings.profile)

    def _start(self, v, why):
        # type: (View, str) -> Action
        args = (('--wait', str(WAIT_START_S), 'connection', 'up') + self._profile_ref(v.net)
                + ('ifname', self.settings.iface))
        return Action('start', args, WAIT_START_S + COMMAND_MARGIN_S,
                      '%s: starting the rover network' % why)

    def _stop(self, v, after, why):
        # type: (View, str, str) -> Action
        args = ('--wait', str(WAIT_STOP_S), 'connection', 'down') + self._profile_ref(v.net)
        return Action('stop', args, WAIT_STOP_S + COMMAND_MARGIN_S,
                      '%s: stopping the rover network' % why, after=after)

    def _connect(self, v, known, left):
        # type: (View, Known, float) -> Action
        """`nmcli connection up` of that profile; its --wait shortened so that
        it ends before the deadline it works against (`left` seconds away)."""
        wait = WAIT_CONNECT_S
        if left != float('inf'):
            wait = max(5, min(WAIT_CONNECT_S, int(left - CONNECT_MARGIN_S)))
        args = ('--wait', str(wait), 'connection', 'up', 'uuid', known.uuid,
                'ifname', self.settings.iface)
        return Action('connect', args, wait + CONNECT_MARGIN_S,
                      'known network %s in range (signal %d, priority %d): connecting it'
                      % (known.name, known.signal, known.priority), target=known.name)

    def _rescan(self, v, quiet):
        # type: (View, bool) -> Action
        args = ('device', 'wifi', 'rescan', 'ifname', self.settings.iface)
        return Action('rescan', args, RESCAN_TIMEOUT_S, 'looking for known networks in range',
                      quiet=quiet)

    # ── reporting ────────────────────────────────────────────────────────
    def _state(self, v, acting):
        # type: (View, bool) -> State
        net = v.net
        ap_ssid = net.ap_ssid or self.settings.ssid
        if acting or self.phase != 'idle':
            active = 'switching'
        elif not v.usable:
            active = 'none'
        elif net.rover:
            active = 'rover'
        elif v.station:
            active = 'home'
        else:
            active = 'none'
        ssid, address, clients = '', '', 0
        if active == 'rover':
            ssid, address, clients = ap_ssid, net.address, net.clients
        elif active == 'home':
            ssid, address = net.ssid or net.connection, net.address
        elif active == 'switching' and self._going_up():
            ssid = ap_ssid
        revert = self.watch.deadline if self.watch is not None else None
        return State(self.mode, active, ssid, address, clients, self._detail(v, active),
                     revert, self.last_id, self.last_result, ap_ssid)

    def _going_up(self):
        # type: () -> bool
        current = self.current
        return self.phase == 'starting' or (current is not None and current.kind == 'start')

    def _detail(self, v, active):
        # type: (View, str) -> str
        net, s = v.net, self.settings
        ap = '"%s"' % (net.ap_ssid or s.ssid)
        if not net.nm:
            text = "The rover's Wi-Fi is restarting."
        elif not net.present:
            text = "The rover's Wi-Fi card is not available."
        elif net.radio is False:
            text = 'Wi-Fi is switched off on the rover.'
        elif not v.usable:
            text = "The rover's Wi-Fi is not ready."
        elif self._going_up():
            text = "Starting the rover's own Wi-Fi network %s." % ap
        elif self.phase == 'searching':
            text = ("Looking for a known Wi-Fi network. If none is found, the rover's own "
                    "network %s comes back within a minute." % ap)
        elif active == 'switching':
            if self.watch is not None and self.watch.kind == 'leave':
                text = ("Looking for a known Wi-Fi network. If none connects within %s, the "
                        "rover's own network %s comes back." % (_duration(s.leave_wait_s), ap))
            else:
                text = 'Looking for a known Wi-Fi network.'
        elif active == 'rover':
            text = "The rover's own Wi-Fi network %s is on, %s." % (ap, _devices(net.clients))
            if self.watch is not None and self.watch.kind == 'start':
                text += (' If no device connects to the rover through it within %s, the rover '
                         'switches back to %s.' % (_duration(s.join_wait_s),
                                                   _MODE_WORDS[self.watch.previous]))
        elif active == 'home':
            text = 'On the Wi-Fi network "%s".' % (net.ssid or net.connection)
            if self.mode == 'rover' and not net.profile:
                text += " The rover's own network is not set up."
            elif self.mode == 'rover' and v.now < self.next_start:
                text += " The rover's own network did not start; the rover tries again."
        elif self.mode == 'home':
            text = 'No Wi-Fi connection. The rover is looking for a known network.'
        elif not net.profile:
            text = "No Wi-Fi connection, and the rover's own network is not set up."
        elif v.now < self.next_start:
            text = ("No Wi-Fi connection. The rover's own network did not start; the rover "
                    "tries again.")
        elif self.mode == 'rover':
            text = "Starting the rover's own Wi-Fi network %s." % ap
        else:
            text = ("No Wi-Fi connection. If no known network connects within %s, the rover "
                    "starts its own network %s." % (_duration(s.station_wait_s), ap))
        if self.note and v.now < self.note_until:
            text = self.note + ' ' + text
        return text

    def _summary(self, v):
        # type: (View) -> str
        net = v.net
        if not v.usable:
            where = 'card not usable (%s)' % ('NetworkManager silent' if not net.nm else
                                             'no device' if not net.present else net.state)
        elif net.rover:
            where = 'rover network "%s", %s, %d reached the rover' % (
                net.ap_ssid or self.settings.ssid, _devices(net.clients), net.reachable)
        elif v.station:
            where = 'station %s (%s)' % (net.ssid or net.connection, net.address or 'no address')
        else:
            where = 'no connection (%s)' % net.state
        extra = []
        if self.watch is not None:
            extra.append('watching request %s (%s, back to %s)' % (self.watch.id or '(no id)',
                                                                  self.watch.kind,
                                                                  self.watch.previous))
        if self.failures:
            extra.append('%d failed start(s) in a row' % self.failures)
        if not net.profile:
            extra.append('no profile %s' % self.settings.profile)
        return 'status: mode %s, %s, phase %s%s' % (self.mode, where, self.phase,
                                                    ''.join('; ' + e for e in extra))
