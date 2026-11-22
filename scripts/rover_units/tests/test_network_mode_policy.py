#!/usr/bin/env python3
"""Tests of the rover network rules (network_mode_policy.py) on a simulated
NetworkManager with a fake clock: one decision per simulated second, no
process, no nmcli.

    python3 -m unittest discover -s scripts/rover_units/tests -v

The simulation (World) behaves as NetworkManager 1.22 on the rover was seen
or is expected to: the station connects by itself a few seconds after the
card is free, a profile the rover network replaced is held back from that
("manually disconnected") until it is brought up by hand, and every command
takes a little time during which the card is connecting or deactivating.
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import network_mode_policy as np  # noqa: E402

AP_UUID = 'aaaaaaaa-0000-4000-8000-00000000000a'
HOME_UUID = '11111111-0000-4000-8000-000000000001'
HOSTEL_UUID = '22222222-0000-4000-8000-000000000002'
OFFICE_UUID = '33333333-0000-4000-8000-000000000003'
HOME, HOSTEL, OFFICE = 'PangMi', 'aohostels FREE Wifi', 'Office'
FRESH_DISARMED = np.Vehicle(0.5, False, True)


class Profile(object):
    def __init__(self, uuid, name, ssid, priority=0, autoconnect=True):
        self.uuid, self.name, self.ssid = uuid, name, ssid
        self.priority, self.autoconnect = priority, autoconnect


class World(object):
    """NetworkManager, the card and the vehicle file, as the policy sees them."""

    def __init__(self):
        self.nm = True
        self.present = True
        self.radio = True
        self.unmanaged = False
        self.profiles = [Profile(HOME_UUID, HOME, HOME), Profile(HOSTEL_UUID, HOSTEL, HOSTEL)]
        self.ap_profile = True
        self.ap_works = True
        self.in_range = {HOME: 70}      # SSID: signal
        self.active = None              # uuid of the active connection
        self.state = 'disconnected'
        self.blocked = set()            # held back from autoconnect
        self.block_replaced = True
        self.autoconnect_s = 5.0
        self.connect_works = True
        self.free_since = None
        self.replaced = None
        self.clients = 0
        self.reachable = 0
        self.vehicle = FRESH_DISARMED
        self.stop_fails = False

    def profile(self, uuid):
        for p in self.profiles:
            if p.uuid == uuid:
                return p
        return None

    def connect_now(self, uuid):
        self.active, self.state = uuid, 'connected'
        self.blocked.discard(uuid)

    def _free(self, now):
        self.active, self.state = None, 'disconnected'
        self.free_since = now

    # NetworkManager on its own, every second.
    def step(self, now, busy):
        if not (self.nm and self.present):
            return
        if self.state == 'connected' and self.active not in (None, AP_UUID):
            if self.profile(self.active).ssid not in self.in_range:
                self._free(now)     # out of range
                return
        if self.state != 'disconnected' or busy:
            return
        if self.free_since is None:
            self.free_since = now
        if now - self.free_since < self.autoconnect_s or not self.connect_works:
            return
        best = self._best(respect_blocks=True)
        if best is not None:
            self.connect_now(best.uuid)

    def _best(self, respect_blocks):
        found = [p for p in self.profiles
                 if p.autoconnect and p.ssid in self.in_range
                 and not (respect_blocks and p.uuid in self.blocked)]
        found.sort(key=lambda p: (-p.priority, -self.in_range[p.ssid]))
        return found[0] if found else None

    def begin(self, action, now):
        """The card while a command runs."""
        if action.kind == 'start':
            if self.active not in (None, AP_UUID):
                self.replaced = self.active
            self.active, self.state = AP_UUID, 'connecting'
        elif action.kind == 'stop':
            if self.active == AP_UUID and not self.stop_fails:
                self.state = 'deactivating'
        elif action.kind == 'connect':
            self.state = 'connecting'

    def finish(self, action, now):
        """(ok, detail) of the command, and the card afterwards."""
        if action.kind == 'start':
            if not (self.ap_profile and self.ap_works):
                self._free(now)
                return False, 'exit code 4: Error: Connection activation failed'
            if self.replaced is not None and self.block_replaced:
                self.blocked.add(self.replaced)
            self.replaced = None
            self.active, self.state = AP_UUID, 'connected'
            return True, ''
        if action.kind == 'stop':
            if self.active != AP_UUID or self.stop_fails:
                return False, "exit code 10: Error: 'rover-ap' is not an active connection."
            self._free(now)
            return True, ''
        if action.kind == 'connect':
            uuid = action.args[action.args.index('uuid') + 1]
            p = self.profile(uuid)
            if p is not None and p.ssid in self.in_range and self.connect_works:
                self.connect_now(uuid)
                return True, ''
            self._free(now)
            return False, 'exit code 4: Error: Connection activation failed'
        return True, ''

    def net(self, wants_networks):
        if not self.nm:
            return np.Net(nm=False, profile_uuid=AP_UUID, ap_ssid='rover')
        if not self.present:
            return np.Net(present=False, state='unknown', profile_uuid=AP_UUID, ap_ssid='rover')
        state = self.state
        if self.unmanaged:
            state = 'unmanaged'
        elif not self.radio:
            state = 'unavailable'
        p = self.profile(self.active) if self.active not in (None, AP_UUID) else None
        rover = self.active == AP_UUID and state == 'connected'
        connection = 'rover-ap' if self.active == AP_UUID else (p.name if p else '')
        ssid = 'rover' if self.active == AP_UUID else (p.ssid if p else '')
        address = ''
        if state == 'connected':
            address = '10.43.0.1' if rover else '192.168.0.248'
        known = ()
        if wants_networks and state == 'disconnected':
            found = [np.Known(q.uuid, q.name, q.ssid, q.priority, self.in_range[q.ssid])
                     for q in self.profiles if q.autoconnect and q.ssid in self.in_range]
            found.sort(key=lambda k: (-k.priority, -k.signal, k.name))
            known = tuple(found)
        return np.Net(state=state, connection=connection, rover=rover, ssid=ssid,
                      address=address, clients=self.clients if rover else 0,
                      reachable=self.reachable if rover else 0,
                      radio=None if state == 'unavailable' and self.radio else self.radio,
                      profile=self.ap_profile, profile_uuid=AP_UUID if self.ap_profile else '',
                      ap_ssid='rover', known=known)


DURATIONS = {'start': 3.0, 'stop': 1.0, 'connect': 4.0, 'rescan': 0.0}


class Rover(object):
    """The policy on a simulated rover: a clock, the World, and an executor
    that takes as long as DURATIONS says."""

    def __init__(self, mode='auto', pending=None, settings=None, connected=True, world=None):
        self.now = 1000.0
        self.world = world or World()
        if connected:
            self.world.connect_now(HOME_UUID)
        self.policy = np.Policy(settings or np.Settings(), mode, pending)
        self.actions = []       # (time, Action)
        self.persists = []      # (time, Persist)
        self.logs = []
        self.last = None
        self.busy = None        # (Action, done at)
        self.durations = dict(DURATIONS)

    def _finish(self, action):
        ok, detail = self.world.finish(action, self.now)
        self.logs += self.policy.action_done(self.now, ok, detail)

    def tick(self, request=None):
        if self.busy is not None and self.now >= self.busy[1]:
            action, self.busy = self.busy[0], None
            self._finish(action)
        self.world.step(self.now, self.busy is not None)
        d = self.policy.decide(self.now, self.world.net(self.policy.wants_networks),
                               self.world.vehicle, request, busy=self.busy is not None)
        self.logs += d.logs
        if d.persist is not None:
            self.persists.append((self.now, d.persist))
        if d.action is not None:
            self.actions.append((self.now, d.action))
            duration = self.durations[d.action.kind]
            if duration <= 0:
                self._finish(d.action)
            else:
                self.busy = (d.action, self.now + duration)
                self.world.begin(d.action, self.now)
        self.last = d
        self.now += 1.0
        return d

    def run(self, seconds):
        for _ in range(int(seconds)):
            self.tick()

    def run_until(self, check, limit=4000):
        for _ in range(limit):
            if check():
                return self.now
            self.tick()
        raise AssertionError('not reached within %d s: %s' % (limit, self.logs[-5:]))

    def request(self, mode, rid='r1', age=0.2):
        return self.tick(np.Request(rid, mode, age))

    def kinds(self, since=0.0):
        return [a.kind for t, a in self.actions if t >= since]

    def times(self, kind, since=0.0):
        return [t for t, a in self.actions if a.kind == kind and t >= since]

    @property
    def state(self):
        return self.last.state

    def join(self, reached=True):
        self.world.clients = 1
        self.world.reachable = 1 if reached else 0

    def leave(self):
        self.world.clients = 0
        self.world.reachable = 0


def on_rover_network(rover):
    return rover.world.active == AP_UUID and rover.world.state == 'connected'


def on_home(rover):
    return rover.world.active == HOME_UUID and rover.world.state == 'connected'


class Case(unittest.TestCase):
    def assert_quiet(self, rover, seconds, kinds=('start', 'stop', 'connect')):
        before = len(rover.actions)
        rover.run(seconds)
        acted = [(t, a.kind) for t, a in rover.actions[before:] if a.kind in kinds]
        self.assertEqual(acted, [], rover.logs[-5:])

    def rover_network_up_in_auto(self, rover=None):
        """Auto, the home network gone: the rover network comes up (rule 4)."""
        rover = rover or Rover()
        rover.world.in_range = {}
        rover.run_until(lambda: on_rover_network(rover))
        rover.tick()
        return rover


# ── Rules 1 to 5 ─────────────────────────────────────────────────────────
class Rule1Rover(Case):
    def test_starts_the_rover_network_at_once_from_home(self):
        rover = Rover('rover')
        rover.tick()
        self.assertEqual(rover.kinds(), ['start'])
        self.assertEqual(rover.actions[0][1].args,
                         ('--wait', '30', 'connection', 'up', 'uuid', AP_UUID, 'ifname', 'wlan0'))
        rover.run(5)
        self.assertTrue(on_rover_network(rover))
        self.assertEqual(rover.state.active, 'rover')
        self.assertEqual(rover.state.address, '10.43.0.1')

    def test_nothing_else_for_hours(self):
        # Home in range, nobody joined, disarmed: rule 5 is auto's, not rover's.
        rover = Rover('rover')
        rover.run(10)
        self.assert_quiet(rover, 4 * 3600)
        self.assertTrue(on_rover_network(rover))
        self.assertEqual(rover.kinds(), ['start'])

    def test_started_again_when_it_drops(self):
        rover = Rover('rover')
        rover.run(10)
        rover.world._free(rover.now)
        rover.run(2)
        self.assertEqual(rover.kinds(), ['start', 'start'])

    def test_failed_starts_wait_10_60_then_900_s(self):
        rover = Rover('rover')
        rover.world.ap_works = False
        rover.run(2000)
        starts = rover.times('start')
        gaps = [b - a for a, b in zip(starts, starts[1:])]
        # Each try takes 3 s (DURATIONS), then the pause.
        self.assertEqual(gaps[:4], [13.0, 63.0, 903.0, 903.0])
        # In between NetworkManager connects the home network by itself.
        self.assertTrue(any('until then NetworkManager may connect' in line for line in rover.logs))
        self.assertEqual(rover.state.active, 'home')

    def test_without_a_profile_nothing_is_started(self):
        rover = Rover('rover')
        rover.world.ap_profile = False
        rover.run(300)
        self.assertEqual(rover.kinds(), [])
        self.assertIn("not set up", rover.state.detail)
        self.assertTrue(any('profile rover-ap does not exist' in line for line in rover.logs))


class Rule2Home(Case):
    def test_stops_the_rover_network_and_brings_the_held_back_profile_up(self):
        world = World()
        world.connect_now(HOME_UUID)
        rover = Rover('rover', world=world, connected=False)
        rover.run(10)                       # the rover network replaced PangMi
        self.assertIn(HOME_UUID, world.blocked)
        rover.policy.mode = 'home'
        rover.run(20)
        kinds = rover.kinds()
        self.assertEqual(kinds[:4], ['start', 'stop', 'rescan', 'connect'])
        connect = [a for _, a in rover.actions if a.kind == 'connect'][0]
        self.assertEqual(connect.args, ('--wait', '30', 'connection', 'up', 'uuid', HOME_UUID,
                                        'ifname', 'wlan0'))
        self.assertTrue(on_home(rover))
        self.assertEqual(rover.state.active, 'home')

    def test_never_the_rover_network_even_after_an_hour_without_a_station(self):
        rover = Rover('home')
        rover.world.in_range = {}
        self.assert_quiet(rover, 3600, kinds=('start',))
        self.assertEqual(rover.state.active, 'none')
        self.assertIn('looking for a known network', rover.state.detail)


class Rule3Auto(Case):
    def test_station_connected_an_hour_does_nothing(self):
        rover = Rover('auto')
        self.assert_quiet(rover, 3600, kinds=('start', 'stop', 'connect', 'rescan'))
        self.assertEqual(rover.state.active, 'home')
        self.assertEqual(rover.state.ssid, HOME)
        self.assertEqual(rover.state.detail, 'On the Wi-Fi network "PangMi".')
        # The rule once, then one status line every ten minutes.
        lines = [line for line in rover.logs if not line.startswith('status:')]
        self.assertEqual(lines, ['rule 3 (auto): connected to a known network '
                                 '(PangMi, 192.168.0.248)'])


class Rule4Fallback(Case):
    def test_rover_network_exactly_60_s_after_the_station_went(self):
        rover = Rover('auto')
        rover.run(10)
        rover.world.in_range = {}
        lost = rover.now
        rover.run(60)
        self.assertEqual(rover.kinds(), [])
        rover.tick()
        self.assertEqual(rover.times('start'), [lost + 60])
        rover.run(5)
        self.assertEqual(rover.state.active, 'rover')

    def test_station_back_within_the_minute_starts_the_count_again(self):
        rover = Rover('auto')
        rover.world.in_range = {}
        rover.world.autoconnect_s = 2.0
        rover.run(50)
        rover.world.in_range = {HOME: 60}
        rover.run_until(lambda: on_home(rover))
        rover.world.in_range = {}
        lost = rover.now
        rover.run(59)
        self.assertEqual(rover.kinds(), [])
        rover.run(3)
        self.assertEqual(rover.times('start'), [lost + 60])

    def test_networkmanager_connecting_gets_at_most_60_s_more(self):
        rover = Rover('auto')
        rover.world.in_range = {}
        rover.tick()
        lost = rover.now - 1
        rover.world.state = 'connecting'    # stuck "connecting" for ever
        rover.run(119)
        self.assertEqual(rover.kinds(), [])
        rover.run(2)
        self.assertEqual(rover.times('start'), [lost + 120])

    def test_waiting_detail(self):
        rover = Rover('auto')
        rover.world.in_range = {}
        rover.run(5)
        self.assertEqual(rover.state.active, 'none')
        self.assertEqual(rover.state.detail,
                         'No Wi-Fi connection. If no known network connects within 60 seconds, '
                         'the rover starts its own network "rover".')


class Rule5Search(Case):
    def test_search_300_s_after_up_finds_home(self):
        rover = self.rover_network_up_in_auto()
        up = rover.policy.rover_since
        rover.world.in_range = {HOME: 50}   # home is back, but the card is busy with the AP
        rover.run_until(lambda: rover.times('stop'))
        self.assertEqual(rover.times('stop'), [up + 300])
        rover.run(15)
        self.assertTrue(on_home(rover))
        self.assertEqual(rover.state.active, 'home')
        # Held back after the rover network replaced it: brought up by hand.
        self.assertIn('connect', rover.kinds())
        self.assertEqual(rover.times('start'), [up - 3])    # no second start

    def test_nothing_found_rover_network_again_after_45_s_and_every_300_s(self):
        rover = self.rover_network_up_in_auto()
        up = rover.policy.rover_since
        rover.run(1200)
        stops = rover.times('stop')
        starts = rover.times('start')[1:]
        self.assertEqual(len(stops), 3)
        self.assertEqual(stops[0], up + 300)
        for stop, start in zip(stops, starts):
            # 1 s for the stop, then 45 s of looking.
            self.assertEqual(start - stop, 46.0)
        # The next search 300 s after the rover network was up again (3 s start).
        self.assertEqual(stops[1] - starts[0], 303.0)
        # Never `nmcli device connect`: it would bring the rover network's profile up.
        self.assertFalse(any('device' in a.args and 'connect' in a.args for _, a in rover.actions))

    def test_no_search_while_a_device_is_joined_then_120_s_after_it_left(self):
        rover = self.rover_network_up_in_auto()
        up = rover.policy.rover_since
        rover.join()
        rover.run(1000)
        self.assertEqual(rover.times('stop'), [])
        rover.leave()
        left = rover.now
        rover.run_until(lambda: rover.times('stop'))
        self.assertEqual(rover.times('stop'), [left + 120])
        self.assertGreater(left + 120, up + 300)

    def test_no_search_when_armed_stale_or_missing(self):
        for vehicle in (np.Vehicle(0.5, True, True),        # armed
                        np.Vehicle(30.0, False, True),      # stale
                        np.Vehicle(None, None, None),       # no file
                        np.Vehicle(0.5, True, False),       # armed, PX4 link gone
                        np.Vehicle(0.5, None, True)):       # no armed line
            rover = self.rover_network_up_in_auto()
            rover.world.vehicle = vehicle
            self.assert_quiet(rover, 1200, kinds=('stop',))

    def test_no_search_when_px4_went_silent_after_armed(self):
        rover = self.rover_network_up_in_auto()
        rover.world.vehicle = np.Vehicle(0.5, True, True)
        rover.run(5)
        rover.world.vehicle = np.Vehicle(0.5, False, False)     # a default "not armed"
        self.assert_quiet(rover, 1200, kinds=('stop',))
        rover.world.vehicle = FRESH_DISARMED                    # PX4 says disarmed again
        rover.run(2)
        self.assertEqual(len(rover.times('stop')), 1)

    def test_armed_during_the_search_brings_the_rover_network_back_at_once(self):
        rover = self.rover_network_up_in_auto()
        rover.run_until(lambda: rover.times('stop'))
        rover.run(5)
        rover.world.vehicle = np.Vehicle(0.5, True, True)
        armed = rover.now
        rover.run(2)
        self.assertEqual(rover.times('start')[-1], armed)
        self.assertTrue(any('armed while looking' in line for line in rover.logs))

    def test_a_connection_in_progress_at_45_s_gets_30_s_more(self):
        rover = self.rover_network_up_in_auto()
        rover.run_until(lambda: rover.times('stop'))
        stop = rover.times('stop')[0]
        rover.run(2)
        rover.world.state = 'connecting'    # NetworkManager trying something slow
        rover.durations['rescan'] = 0.0
        rover.run_until(lambda: len(rover.times('start')) == 2)
        # Searching from stop + 1; 45 s + 30 s.
        self.assertEqual(rover.times('start')[1], stop + 1 + 75)

    def test_searching_is_switching(self):
        rover = self.rover_network_up_in_auto()
        rover.run_until(lambda: rover.times('stop'))
        rover.run(3)
        self.assertEqual(rover.state.active, 'switching')
        self.assertIn('comes back within a minute', rover.state.detail)


# ── Requests: rules 6, 7, 8 ──────────────────────────────────────────────
class Rule6RequestRover(Case):
    def test_no_device_back_to_the_mode_before_180_s_after_up(self):
        rover = Rover('auto')
        rover.run(5)
        rover.request('rover')
        self.assertEqual(rover.policy.mode, 'rover')
        self.assertEqual(rover.persists[-1][1], np.Persist('rover', np.Pending('start', 'auto', 'r1')))
        rover.run_until(lambda: on_rover_network(rover))
        rover.tick()
        up = rover.policy.rover_since
        self.assertEqual(rover.state.revert_deadline, up + 180)
        self.assertIn('within 3 minutes, the rover switches back to automatic mode',
                      rover.state.detail)
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r1', ''))
        rover.run_until(lambda: rover.times('stop'))
        self.assertEqual(rover.times('stop'), [up + 180])
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.persists[-1][1], np.Persist('auto', None))
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r1', 'reverted'))
        rover.run(20)
        self.assertTrue(on_home(rover))     # brought up by hand: it was held back
        self.assertIn("No device joined the rover's own network", rover.state.detail)

    def test_a_device_that_reaches_the_rover_confirms_it(self):
        rover = Rover('home')
        rover.request('rover')
        rover.run_until(lambda: on_rover_network(rover))
        rover.run(100)
        rover.join()
        rover.tick()
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r1', 'ok'))
        self.assertEqual(rover.persists[-1][1], np.Persist('rover', None))
        self.assertIsNone(rover.state.revert_deadline)
        rover.leave()
        self.assert_quiet(rover, 3600)
        self.assertEqual(rover.policy.mode, 'rover')

    def test_joined_without_reaching_the_rover_does_not_confirm(self):
        # A phone that joined but got no address must not make it stick.
        rover = Rover('home')
        rover.request('rover')
        rover.run_until(lambda: on_rover_network(rover))
        rover.join(reached=False)
        rover.run(200)
        self.assertEqual(rover.policy.mode, 'home')
        self.assertEqual(rover.state.last_result, 'reverted')

    def test_failed_start_reverts_at_once(self):
        rover = Rover('auto')
        rover.world.ap_works = False
        rover.request('rover')
        rover.run(6)
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.state.last_result, 'failed')
        self.assertEqual(rover.persists[-1][1], np.Persist('auto', None))
        self.assertIn("did not start, so the rover switched back", rover.state.detail)
        rover.run(30)
        self.assertTrue(on_home(rover))

    def test_already_on_the_rover_network_is_ok_at_once(self):
        rover = self.rover_network_up_in_auto()
        rover.request('rover', 'r9')
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r9', 'ok'))
        self.assertEqual(rover.persists[-1][1], np.Persist('rover', None))

    def test_without_a_profile_it_fails_and_nothing_changes(self):
        rover = Rover('auto')
        rover.world.ap_profile = False
        rover.request('rover')
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.state.last_result, 'failed')
        self.assertEqual(rover.persists, [])
        self.assertEqual(rover.kinds(), [])


class Rule7RequestLeave(Case):
    def test_home_requested_no_station_within_90_s_rover_network_back(self):
        rover = Rover('rover', connected=False)
        rover.world.in_range = {}
        rover.run(10)
        rover.request('home')
        self.assertEqual(rover.persists[-1][1], np.Persist('home', np.Pending('leave', 'rover', 'r1')))
        stop = rover.times('stop')[0]
        rover.run_until(lambda: len(rover.times('start')) == 2)
        # Down at stop + 1 (1 s), then 90 s for a station.
        self.assertEqual(rover.times('start')[1], stop + 1 + 90)
        self.assertEqual(rover.policy.mode, 'rover')
        self.assertEqual(rover.state.last_result, 'reverted')
        self.assertEqual(rover.persists[-1][1], np.Persist('rover', None))
        rover.run(5)
        self.assertTrue(on_rover_network(rover))
        self.assertIn("own network is back on", rover.state.detail)

    def test_station_connects_confirms(self):
        rover = Rover('rover')
        rover.run(10)
        rover.request('home')
        rover.run(20)
        self.assertTrue(on_home(rover))
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r1', 'ok'))
        self.assertEqual(rover.persists[-1][1], np.Persist('home', None))
        self.assert_quiet(rover, 1000)

    def test_auto_requested_on_the_rover_network_leaves_it_at_once(self):
        rover = Rover('rover')
        rover.run(10)
        rover.request('auto')
        self.assertEqual(rover.kinds()[-1], 'stop')
        rover.run(20)
        self.assertTrue(on_home(rover))
        self.assertEqual(rover.state.last_result, 'ok')
        self.assertEqual(rover.policy.mode, 'auto')

    def test_rule_4_waits_for_the_watch(self):
        # auto requested, no station: 90 s of rule 7, not 60 s of rule 4.
        rover = Rover('rover', connected=False)
        rover.world.in_range = {}
        rover.run(10)
        rover.request('auto')
        stop = rover.times('stop')[0]
        rover.run(80)
        self.assertEqual(len(rover.times('start')), 1)
        rover.run(20)
        self.assertEqual(rover.times('start')[1], stop + 91)
        self.assertEqual(rover.policy.mode, 'rover')

    def test_the_stop_that_did_not_take_fails_and_stays(self):
        rover = Rover('rover')
        rover.run(10)
        rover.world.stop_fails = True
        rover.request('home')
        rover.run(3)
        self.assertEqual(rover.policy.mode, 'rover')
        self.assertEqual(rover.state.last_result, 'failed')
        self.assertTrue(on_rover_network(rover))
        # Reverted in the same tick: rule 2 of the requested mode never got
        # to stop the rover network a second time.
        self.assertEqual(rover.kinds(), ['start', 'stop'])
        rover.world.stop_fails = False
        self.assert_quiet(rover, 600)       # no stop every second

    def test_a_request_while_nmcli_does_not_answer_waits_for_the_card(self):
        # Review finding: judged on a tick without NetworkManager, the request
        # took the rover network for down and skipped its guard; mode home
        # then stopped it with nothing to bring it back.
        rover = self.rover_network_up_in_auto()
        rover.world.nm = False                  # nmcli times out for a few ticks
        rover.tick(np.Request('r1', 'home', 0.2))
        rover.run(3)
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r1', ''))
        self.assertTrue(any('request r1 waits until wlan0 can be used' in line
                            for line in rover.logs))
        rover.world.nm = True                   # the rover network was up all along
        rover.run(120)
        self.assertEqual(rover.policy.mode, 'auto')     # back: no station within 90 s
        self.assertEqual(rover.state.last_result, 'reverted')
        self.assertTrue(on_rover_network(rover))

    def test_a_request_fails_when_the_card_stays_unusable(self):
        rover = Rover('auto')
        rover.world.nm = False
        rover.tick(np.Request('r1', 'rover', 0.2))
        rover.run(61)
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r1', 'failed'))
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertIn("Wi-Fi was not ready", rover.state.detail)
        rover.world.nm = True
        self.assert_quiet(rover, 30, kinds=('start',))

    def test_the_revert_comes_on_time_attempts_are_shortened(self):
        world = World()
        world.connect_works = False             # every attempt runs its full --wait
        world.in_range = {HOME: 60}
        world.active, world.state = AP_UUID, 'connected'
        rover = Rover('rover', connected=False, world=world)
        rover.durations['connect'] = 0.0
        rover.run(3)
        rover.request('home')
        down = rover.times('stop')[0] + 1
        deadline = down + 90
        for t, a in rover.actions:
            if a.kind == 'connect':
                wait = int(a.args[a.args.index('--wait') + 1])
                self.assertLessEqual(t + a.timeout_s, deadline, (t, a.args))
                self.assertLessEqual(wait, 30)
        rover.run(100)
        self.assertEqual(rover.times('start')[0], deadline)


class Rule8Armed(Case):
    def test_refused_when_the_fresh_vehicle_file_says_armed(self):
        rover = Rover('auto')
        rover.world.vehicle = np.Vehicle(0.5, True, True)
        rover.request('rover', 'r5')
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r5', 'refused'))
        self.assertEqual(rover.state.detail, 'Not switched: the rover is armed. Disarm it first. '
                                             'On the Wi-Fi network "PangMi".')
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.persists, [])
        self.assert_quiet(rover, 300)
        self.assertEqual(rover.state.last_result, 'refused')
        self.assertEqual(rover.state.detail, 'On the Wi-Fi network "PangMi".')  # the note went

    def test_armed_with_the_flight_controller_link_gone_is_armed(self):
        rover = Rover('auto')
        rover.world.vehicle = np.Vehicle(0.5, True, False)
        rover.request('rover')
        self.assertEqual(rover.state.last_result, 'refused')

    def test_stale_after_armed_is_still_armed(self):
        rover = Rover('rover')
        rover.run(5)
        rover.world.vehicle = np.Vehicle(0.5, True, True)
        rover.run(2)
        rover.world.vehicle = np.Vehicle(40.0, True, True)     # rover_monitor went silent
        rover.request('home')
        self.assertEqual(rover.state.last_result, 'refused')
        self.assertEqual(rover.policy.mode, 'rover')

    def test_stale_after_disarmed_or_no_file_starting_relies_on_rover_monitor(self):
        for vehicle in (np.Vehicle(40.0, False, True), np.Vehicle()):
            rover = Rover('auto')
            rover.run(2)
            rover.world.vehicle = vehicle
            rover.request('rover')
            self.assertEqual(rover.policy.mode, 'rover')
            self.assertEqual(rover.kinds(), ['start'])

    def test_leaving_needs_a_fresh_vehicle_file(self):
        # Stale or missing counts as armed for leaving the rover network: the
        # devices on it would lose the page, and its E-STOP.
        for vehicle in (np.Vehicle(40.0, False, True), np.Vehicle()):
            rover = Rover('rover')
            rover.run(10)
            rover.world.vehicle = vehicle
            rover.request('home')
            self.assertEqual(rover.state.last_result, 'refused')
            self.assertEqual(rover.policy.mode, 'rover')
            self.assertIn('cannot tell whether it is armed', rover.state.detail)
            self.assertEqual(rover.kinds(), ['start'])


class Requests(Case):
    def test_garbage_fails_and_changes_nothing(self):
        for text in ('', 'hello', 'mode=', 'id=x\nmode=everything\n', '\x00\x01=\x02',
                     'id=q\nmode=rover\nrequested=soon\n'):
            rover = Rover('auto')
            rover.tick(np.parse_request(text, 1795000000.0))
            self.assertEqual(rover.state.last_result, 'failed', text)
            self.assertEqual(rover.policy.mode, 'auto')
            self.assertEqual(rover.kinds(), [])
            self.assertIn('not valid', rover.state.detail)

    def test_older_than_60_s_or_from_the_future_fails(self):
        for age in (61.0, -61.0, 3600.0):
            rover = Rover('auto')
            rover.request('rover', age=age)
            self.assertEqual(rover.state.last_result, 'failed')
            self.assertEqual(rover.kinds(), [])
        rover = Rover('auto')
        rover.request('rover', age=59.0)
        self.assertEqual(rover.kinds(), ['start'])

    def test_a_request_while_a_command_runs_waits_for_it(self):
        rover = Rover('rover', connected=False)
        rover.tick()                        # start runs 3 s
        rover.tick(np.Request('r2', 'home', 0.1))
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r2', ''))
        self.assertEqual(rover.kinds(), ['start'])
        rover.run(3)
        self.assertEqual(rover.kinds()[:2], ['start', 'stop'])
        self.assertEqual(rover.times('stop'), [rover.times('start')[0] + 3])

    def test_the_newest_request_wins(self):
        rover = Rover('rover', connected=False)
        rover.tick()
        rover.tick(np.Request('r2', 'home', 0.1))
        rover.tick(np.Request('r3', 'rover', 0.1))
        self.assertTrue(any('request r2 replaced by request r3' in line for line in rover.logs))
        rover.run(10)
        self.assertEqual(rover.kinds(), ['start'])
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r3', 'ok'))

    def test_same_mode_nothing_to_switch_is_ok(self):
        rover = Rover('auto')
        rover.request('auto', 'r7')
        self.assertEqual((rover.state.last_id, rover.state.last_result), ('r7', 'ok'))
        self.assertEqual(rover.persists[-1][1], np.Persist('auto', None))
        self.assertEqual(rover.kinds(), [])

    def test_home_requested_on_home_is_ok_and_kept(self):
        rover = Rover('auto')
        rover.request('home')
        self.assertEqual(rover.state.last_result, 'ok')
        rover.world.in_range = {}
        self.assert_quiet(rover, 600, kinds=('start',))

    def test_a_new_request_during_a_watch_keeps_its_way_back(self):
        rover = Rover('home')
        rover.request('rover', 'r1')            # watch: back to home
        rover.run_until(lambda: on_rover_network(rover))
        rover.tick(np.Request('r2', 'rover', 0.1))
        self.assertEqual(rover.persists[-1][1], np.Persist('rover', np.Pending('start', 'home', 'r1')))
        rover.run(200)
        self.assertEqual(rover.policy.mode, 'home')
        self.assertEqual(rover.state.last_result, 'reverted')


# ── Start, restart, NetworkManager and the card ──────────────────────────
class Boot(Case):
    def test_auto_networkmanager_connects_home_by_itself(self):
        rover = Rover('auto', connected=False)
        rover.world.autoconnect_s = 20.0
        self.assert_quiet(rover, 600)
        self.assertTrue(on_home(rover))

    def test_auto_nothing_known_rover_network_after_60_s(self):
        rover = Rover('auto', connected=False)
        rover.world.in_range = {}
        rover.run(62)
        self.assertEqual(rover.times('start'), [1060.0])

    def test_rover_at_once(self):
        rover = Rover('rover', connected=False)
        rover.tick()
        self.assertEqual(rover.kinds(), ['start'])

    def test_home_never(self):
        rover = Rover('home', connected=False)
        rover.world.in_range = {}
        self.assert_quiet(rover, 1200, kinds=('start',))

    def test_an_unconfirmed_rover_request_is_watched_again(self):
        rover = Rover('rover', pending=np.Pending('start', 'home', 'r1'), connected=False)
        rover.run(5)
        self.assertEqual(rover.state.last_id, 'r1')
        self.assertTrue(on_rover_network(rover))
        up = rover.policy.rover_since
        rover.run_until(lambda: rover.times('stop'))
        self.assertEqual(rover.times('stop'), [up + 180])
        self.assertEqual(rover.policy.mode, 'home')
        # Back to home, guarded: auto unless a station connects.
        self.assertEqual(rover.persists[-1][1],
                         np.Persist('home', np.Pending('leave', 'auto', '', True)))
        rover.run(20)
        self.assertTrue(on_home(rover))
        self.assertEqual(rover.persists[-1][1], np.Persist('home', None))
        self.assertEqual(rover.state.last_result, 'reverted')     # the guard answers nothing

    def test_an_unconfirmed_guard_is_watched_again(self):
        rover = Rover('home', pending=np.Pending('leave', 'auto', '', True), connected=False)
        rover.world.in_range = {}
        rover.run(92)
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.times('start'), [1090.0])
        self.assertEqual(rover.state.last_id, '')

    def test_an_unconfirmed_home_request_is_watched_again(self):
        rover = Rover('home', pending=np.Pending('leave', 'rover', 'r1'), connected=False)
        rover.world.in_range = {}
        rover.run(92)
        self.assertEqual(rover.policy.mode, 'rover')
        # The card was usable and free from the first second: 90 s from there.
        self.assertEqual(rover.times('start'), [1090.0])
        self.assertEqual(rover.state.last_result, 'reverted')

    def test_an_unconfirmed_home_request_with_the_rover_network_up_carries_on(self):
        world = World()
        world.active, world.state = AP_UUID, 'connected'
        rover = Rover('home', pending=np.Pending('leave', 'rover', 'r1'), connected=False,
                      world=world)
        rover.run(20)
        self.assertEqual(rover.kinds()[0], 'stop')
        self.assertTrue(on_home(rover))
        self.assertEqual(rover.state.last_result, 'ok')

    def test_a_pending_that_does_not_fit_the_mode_is_ignored(self):
        self.assertIsNone(np.Policy(mode='home', pending=np.Pending('start', 'auto', 'x')).watch)
        self.assertIsNone(np.Policy(mode='rover', pending=np.Pending('leave', 'auto', 'x')).watch)
        self.assertIsNone(np.Policy(mode='auto', pending=np.Pending('leave', 'bogus', 'x')).watch)

    def test_unknown_mode_is_auto(self):
        self.assertEqual(np.Policy(mode='everything').mode, 'auto')


class NetworkManagerAndCard(Case):
    def test_networkmanager_restart_does_nothing_then_starts_over(self):
        rover = Rover('auto')
        rover.run(5)
        rover.world.nm = False
        rover.run(20)
        self.assertEqual(rover.state.active, 'none')
        self.assertEqual(rover.state.detail, "The rover's Wi-Fi is restarting.")
        self.assertEqual(rover.kinds(), [])
        rover.world.nm = True
        rover.world.active, rover.world.state = None, 'disconnected'
        rover.world.in_range = {}
        back = rover.now
        rover.run(61)
        self.assertEqual(rover.times('start'), [back + 60])
        self.assertTrue(any('NetworkManager does not answer' in line for line in rover.logs))

    def test_card_gone_during_a_driver_reload(self):
        rover = Rover('rover')
        rover.run(10)
        rover.world.present = False
        rover.run(30)
        self.assertEqual(rover.state.active, 'none')
        self.assertEqual(rover.kinds(), ['start'])
        rover.world.present = True
        rover.world.active, rover.world.state = None, 'disconnected'
        rover.run(2)
        self.assertEqual(rover.kinds(), ['start', 'start'])

    def test_failures_before_a_networkmanager_restart_do_not_hold_back_the_next_start(self):
        rover = Rover('rover')
        rover.world.ap_works = False
        rover.run(200)                      # 3 failures: next try in 900 s
        rover.world.ap_works = True
        rover.world.nm = False
        rover.run(5)
        rover.world.nm = True
        rover.run(5)
        self.assertTrue(on_rover_network(rover))

    def test_a_card_that_stumbles_at_every_start_keeps_the_pauses(self):
        class Stumbling(World):
            """The firmware resets at each failed start: unavailable for 2 s."""
            back = 0.0

            def finish(self, action, now):
                result = World.finish(self, action, now)
                if action.kind == 'start' and not result[0]:
                    self.radio, self.back = False, now + 2.0
                return result

            def step(self, now, busy):
                if not self.radio and now >= self.back:
                    self.radio = True
                World.step(self, now, busy)

        rover = Rover('rover', connected=False, world=Stumbling())
        rover.world.in_range = {}
        rover.world.ap_works = False
        rover.run(1500)
        starts = rover.times('start')
        # A blip after every failed start, and still the pauses between them.
        self.assertEqual(len([line for line in rover.logs if 'usable again' in line]), len(starts))
        self.assertEqual([b - a for a, b in zip(starts, starts[1:])], [13.0, 63.0, 903.0])

    def test_radio_off_and_unmanaged_are_left_alone(self):
        for attribute in ('radio', 'unmanaged'):
            rover = Rover('rover', connected=False)
            if attribute == 'radio':
                rover.world.radio = False
            else:
                rover.world.unmanaged = True
            self.assert_quiet(rover, 600)
            self.assertEqual(rover.state.active, 'none')

    def test_a_gap_between_decisions_starts_the_timers_again(self):
        rover = Rover('auto')
        rover.world.in_range = {}
        rover.run(50)
        rover.now += 30                     # the process was stuck
        rover.run(50)
        self.assertEqual(rover.kinds(), [])
        rover.run(12)
        self.assertEqual(len(rover.times('start')), 1)


class Leaving(Case):
    def test_best_known_network_first_priority_then_signal_then_networkmanager(self):
        world = World()
        world.profiles.append(Profile(OFFICE_UUID, OFFICE, OFFICE, priority=10))
        world.in_range = {HOME: 90, HOSTEL: 40, OFFICE: 20}
        world.connect_works = False
        world.active, world.state = AP_UUID, 'connected'
        rover = Rover('rover', connected=False, world=world)
        rover.run(3)
        rover.request('home')
        rover.run(60)
        targets = [a.target for _, a in rover.actions if a.kind == 'connect']
        self.assertEqual(targets[:3], [OFFICE, HOME, HOSTEL])
        # Then again, a while later each; never `nmcli device connect`.
        self.assertEqual(targets[3:6], [OFFICE, HOME, HOSTEL])
        self.assertFalse(any('device' in a.args and 'connect' in a.args for _, a in rover.actions))

    def test_no_attempt_with_less_than_20_s_left(self):
        rover = Rover('rover', connected=False)
        rover.world.in_range = {}
        rover.run(5)
        rover.request('home')
        rover.run(120)
        for t, a in rover.actions:
            if a.kind == 'connect':
                self.assertLessEqual(t, rover.times('stop')[0] + 1 + 90 - 20)

    def test_home_found_with_the_rover_network_up_is_left_guarded(self):
        # Mode home and the rover network up, no request to answer for (a
        # mode file edited by hand, a profile brought up by hand): stopped,
        # but never into nothing: auto when no station comes.
        world = World()
        world.in_range = {}
        world.active, world.state = AP_UUID, 'connected'
        rover = Rover('home', connected=False, world=world)
        rover.tick()
        self.assertEqual(rover.kinds(), ['stop'])
        self.assertEqual(rover.persists[-1][1], np.Persist('home', np.Pending('leave', 'auto', '', True)))
        down = rover.times('stop')[0] + 1
        rover.run(95)
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.times('start'), [down + 90])
        self.assertIn('(automatic mode)', rover.state.detail)
        self.assertEqual(rover.state.last_result, '')

    def test_reverting_to_home_out_of_range_ends_in_auto_not_in_nothing(self):
        # Review finding: rule 6 back to home, but home went out of range meanwhile.
        rover = Rover('home')
        rover.request('rover')
        rover.run_until(lambda: on_rover_network(rover))
        rover.world.in_range = {}               # the rover was carried away from home
        rover.run(180 + 100)
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertTrue(on_rover_network(rover))
        self.assertEqual(rover.state.last_result, 'reverted')

    def test_reverting_to_home_in_range_stays_home(self):
        rover = Rover('home')
        rover.request('rover')
        rover.run(200)
        self.assertTrue(on_home(rover))
        self.assertEqual(rover.policy.mode, 'home')
        self.assertIsNone(rover.policy.watch)
        self.assertEqual(rover.persists[-1][1], np.Persist('home', None))

    def test_a_rover_request_during_the_search_is_watched(self):
        # Review finding: answered ok, it stuck unconfirmed when the start failed.
        rover = self.rover_network_up_in_auto()
        rover.run_until(lambda: rover.times('stop'))
        rover.run(5)                            # searching, the rover network down
        rover.world.ap_works = False
        rover.request('rover', 'r4')
        self.assertEqual(rover.persists[-1][1], np.Persist('rover', np.Pending('start', 'auto', 'r4')))
        rover.run(5)
        self.assertEqual(rover.policy.mode, 'auto')
        self.assertEqual(rover.state.last_result, 'failed')

    def test_joined_devices_that_cannot_be_read_keep_the_rover_network_up(self):
        rover = self.rover_network_up_in_auto()
        world_net = rover.world.net
        rover.world.net = lambda wants: world_net(wants)._replace(clients_known=False)
        self.assert_quiet(rover, 1200, kinds=('stop',))


class StateFile(Case):
    def test_the_text(self):
        state = np.State('auto', 'rover', 'rover', '10.43.0.1', 2,
                         'The rover\'s own Wi-Fi network "rover" is on, 2 devices joined.',
                         None, 'cmd-17', 'ok', 'rover')
        self.assertEqual(np.render_state(state, 1795000000, 1795000180),
                         'updated=1795000000\nmode=auto\nactive=rover\nssid=rover\n'
                         'address=10.43.0.1\nclients=2\n'
                         'detail=The rover\'s own Wi-Fi network "rover" is on, 2 devices joined.\n'
                         'revert_at=1795000180\nlast_id=cmd-17\nlast_result=ok\nrover_ssid=rover\n')

    def test_one_line_per_key_whatever_comes_in(self):
        state = np.State('everything', 'sideways', 'evil\nssid', '', 0, 'two\nlines\r\x00',
                         None, 'id\nwith=more', '', 'new\nline')
        text = np.render_state(state, 1, 0)
        self.assertEqual(len(text.splitlines()), 11)
        fields = dict(line.split('=', 1) for line in text.splitlines())
        self.assertEqual((fields['mode'], fields['active']), ('auto', 'none'))
        self.assertEqual(fields['last_id'], 'id')
        self.assertEqual(fields['detail'], 'two lines')

    def test_rover_ssid_is_there_on_home_too(self):
        rover = Rover('auto')
        rover.tick()
        self.assertEqual(rover.state.rover_ssid, 'rover')
        self.assertEqual(rover.state.active, 'home')

    def test_active_values(self):
        rover = Rover('auto')
        rover.tick()
        self.assertEqual(rover.state.active, 'home')
        rover.request('rover')
        self.assertEqual(rover.state.active, 'switching')
        self.assertEqual(rover.state.ssid, 'rover')
        rover.run(5)
        self.assertEqual(rover.state.active, 'rover')
        self.assertEqual(rover.state.clients, 0)


class Parsing(unittest.TestCase):
    def test_request(self):
        self.assertEqual(np.parse_request('id=c1\nmode=Rover\nrequested=1795000000\n', 1795000002.5),
                         np.Request('c1', 'rover', 2.5))
        self.assertTrue(np.parse_request('mode=home\n', 0.0).error)     # no requested=
        self.assertTrue(np.parse_request('id=c2\n', 0.0).error)
        self.assertEqual(np.parse_request('id=c2\n', 0.0).id, 'c2')

    def test_id_is_kept_as_it_is_up_to_128_bytes(self):
        self.assertEqual(np.clean_id('3f2a-41c9 x:y=z'), '3f2a-41c9 x:y=z')
        self.assertEqual(len(np.clean_id('a' * 300).encode('utf-8')), 128)
        self.assertLessEqual(len(np.clean_id('é' * 100).encode('utf-8')), 128)
        self.assertEqual(np.clean_id('first\nsecond'), 'first')

    def test_vehicle(self):
        self.assertEqual(np.parse_vehicle('updated=100\narmed=0\npx4_connected=1\n', 102.0),
                         np.Vehicle(2.0, False, True))
        self.assertEqual(np.parse_vehicle('armed=1\n', 102.0), np.Vehicle())
        self.assertEqual(np.parse_vehicle('updated=x\narmed=1\n', 102.0), np.Vehicle())

    def test_mode_and_pending(self):
        self.assertEqual(np.parse_mode('rover\n'), 'rover')
        self.assertEqual(np.parse_mode('# chosen on the page\nmode=home\n'), 'home')
        self.assertIsNone(np.parse_mode('everything\n'))
        self.assertIsNone(np.parse_mode(''))
        pending = np.Pending('start', 'home', 'c9')
        self.assertEqual(np.parse_pending(np.render_pending(pending)), pending)
        self.assertIsNone(np.parse_pending('kind=sideways\nprevious=home\n'))


if __name__ == '__main__':
    unittest.main()
