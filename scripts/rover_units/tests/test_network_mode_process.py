#!/usr/bin/env python3
"""Tests of network_mode.py, the process around the rules: the reader, the
executor and the whole service against fake `nmcli`, `iw`, `ip` and
`systemctl` on PATH (small scripts that keep NetworkManager's state in files,
change it as NetworkManager would and record every call), on a fake clock.

    python3 -m unittest discover -s scripts/rover_units/tests -v

Nothing here talks to NetworkManager, the Wi-Fi card or systemd: the fakes
are first on PATH and network_mode.Config names the commands as on the rover.
"""
import os
import shutil
import stat
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import network_mode as nm  # noqa: E402
import network_mode_policy as np  # noqa: E402

AP_UUID = 'aaaaaaaa-0000-4000-8000-00000000000a'
HOME_UUID = '11111111-0000-4000-8000-000000000001'
HOSTEL_UUID = '22222222-0000-4000-8000-000000000002'

FAKE_NMCLI = r'''#!/bin/sh
# Fake nmcli: answers from files in $FAKE_NM_DIR, changes them as
# NetworkManager would, records every call. Never talks to NetworkManager.
d="${FAKE_NM_DIR:?}"
printf 'nmcli %s\n' "$*" >> "$d/calls"
if [ ! -e "$d/running" ]; then
    echo "Error: NetworkManager is not running." >&2
    exit 8
fi
fields=""
while [ $# -gt 0 ]; do
    case "$1" in
        -t) shift ;;
        -f) fields="$2"; shift 2 ;;
        --wait) shift 2 ;;
        *) break ;;
    esac
done
name_of() { awk -F: -v u="$1" '$2 == u { print $1; exit }' "$d/profiles"; }
uuid_of() { awk -F: -v n="$1" '$1 == n { print $2; exit }' "$d/profiles"; }
free() { : > "$d/con"; : > "$d/uuid"; : > "$d/addr"; echo "30 (disconnected)" > "$d/state"; }
activate() {
    [ -e "$d/hang_up" ] && exec sleep 60
    if [ -e "$d/fail_up_$1" ]; then
        free
        echo "Error: Connection activation failed: (fake) refused" >&2
        exit 4
    fi
    name_of "$1" > "$d/con"; echo "$1" > "$d/uuid"; echo "100 (connected)" > "$d/state"
    if [ -e "$d/addr_$1" ]; then cat "$d/addr_$1" > "$d/addr"; else echo "192.168.0.248/24" > "$d/addr"; fi
    echo "Connection successfully activated (D-Bus active path: /org/freedesktop/NetworkManager/ActiveConnection/7)"
}
case "$1 $2" in
    "device show")
        if [ ! -e "$d/present" ]; then echo "Error: Device '$3' not found." >&2; exit 10; fi
        case ",$fields," in *,GENERAL.CON-UUID,*)
            if [ -e "$d/no_con_uuid" ]; then
                echo "Error: invalid field 'GENERAL.CON-UUID'; allowed fields: GENERAL.STATE,..." >&2
                exit 2
            fi ;;
        esac
        echo "GENERAL.STATE:$(cat "$d/state")"
        echo "GENERAL.CONNECTION:$(cat "$d/con")"
        case ",$fields," in *,GENERAL.CON-UUID,*) echo "GENERAL.CON-UUID:$(cat "$d/uuid")" ;; esac
        a="$(cat "$d/addr")"
        [ -n "$a" ] && echo "IP4.ADDRESS[1]:$a"
        exit 0 ;;
    "connection show")
        if [ "$3" = uuid ]; then
            [ -e "$d/wifi_$4" ] || { echo "Error: $4 - no such connection profile." >&2; exit 10; }
            cat "$d/wifi_$4"
            exit 0
        fi
        cat "$d/profiles"
        exit 0 ;;
    "connection up")
        if [ "$3" = uuid ]; then u="$4"; else u="$(uuid_of "$4")"; fi
        activate "$u"
        exit 0 ;;
    "connection down")
        if [ "$3" = uuid ]; then u="$4"; else u="$(uuid_of "$4")"; fi
        if [ "$(cat "$d/uuid")" != "$u" ]; then
            echo "Error: '$4' is not an active connection." >&2
            exit 10
        fi
        free
        exit 0 ;;
    "device connect")
        if [ -s "$d/connect_any" ]; then activate "$(cat "$d/connect_any")"; exit 0; fi
        echo "Error: Connection activation failed: No suitable network found." >&2
        exit 4 ;;
    "device wifi")
        case "$3" in
            rescan) exit 0 ;;
            list) [ -e "$d/visible" ] && cat "$d/visible"; exit 0 ;;
        esac ;;
    "radio wifi")
        cat "$d/radio"
        exit 0 ;;
esac
echo "Error: the fake nmcli does not know: $*" >&2
exit 2
'''

FAKE_IW = r'''#!/bin/sh
printf 'iw %s\n' "$*" >> "${FAKE_NM_DIR:?}/calls"
if [ -e "$FAKE_NM_DIR/iw_fails" ]; then
    echo "command failed: Operation not supported (-95)" >&2
    exit 1
fi
[ -e "$FAKE_NM_DIR/stations" ] && cat "$FAKE_NM_DIR/stations"
exit 0
'''

FAKE_IP = r'''#!/bin/sh
printf 'ip %s\n' "$*" >> "${FAKE_NM_DIR:?}/calls"
[ -e "$FAKE_NM_DIR/neigh" ] && cat "$FAKE_NM_DIR/neigh"
exit 0
'''

FAKE_SYSTEMCTL = r'''#!/bin/sh
printf 'systemctl %s\n' "$*" >> "${FAKE_NM_DIR:?}/calls"
exit 0
'''

PHONE = 'f2:6e:0b:aa:bb:01'
STATION_DUMP = ('Station %s (on wlan0)\n\tinactive time:\t304 ms\n\trx bytes:\t18816\n'
                '\tauthorized:\tyes\n\tauthenticated:\tyes\n\tassociated:\tyes\n'
                '\tconnected time:\t27 seconds\n' % PHONE)


class FakeNetworkManager(object):
    """The fakes first on PATH, and the rover as measured on 2026-11-22:
    wlan0 on PangMi, the saved profiles PangMi and aohostels FREE Wifi, and
    rover-ap as the installer creates it."""

    def __init__(self, root):
        self.dir = os.path.join(root, 'nm')
        bin_dir = os.path.join(root, 'bin')
        os.makedirs(self.dir)
        os.makedirs(bin_dir)
        for name, text in (('nmcli', FAKE_NMCLI), ('iw', FAKE_IW), ('ip', FAKE_IP),
                           ('systemctl', FAKE_SYSTEMCTL)):
            path = os.path.join(bin_dir, name)
            with open(path, 'w') as handle:
                handle.write(text)
            os.chmod(path, stat.S_IRWXU)
        self._saved = dict((k, os.environ.get(k)) for k in ('PATH', 'FAKE_NM_DIR'))
        os.environ['PATH'] = bin_dir + os.pathsep + os.environ.get('PATH', '')
        os.environ['FAKE_NM_DIR'] = self.dir
        self.write('profiles', 'PangMi:%s:802-11-wireless:yes:0\n'
                               'aohostels FREE Wifi:%s:802-11-wireless:yes:0\n'
                               'rover-ap:%s:802-11-wireless:no:0\n'
                               'Wired connection 1:44444444-0000-4000-8000-000000000004:'
                               '802-3-ethernet:yes:-999\n' % (HOME_UUID, HOSTEL_UUID, AP_UUID))
        self.write('wifi_' + HOME_UUID, '802-11-wireless.ssid:PangMi\n'
                                        '802-11-wireless.mode:infrastructure\n')
        self.write('wifi_' + HOSTEL_UUID, '802-11-wireless.ssid:aohostels FREE Wifi\n'
                                          '802-11-wireless.mode:infrastructure\n')
        self.write('wifi_' + AP_UUID, '802-11-wireless.ssid:rover\n802-11-wireless.mode:ap\n')
        self.write('addr_' + AP_UUID, '10.43.0.1/24\n')
        self.write('radio', 'enabled\n')
        self.flag('running')
        self.flag('present')
        self.station(HOME_UUID, 'PangMi')

    def close(self):
        for key, value in self._saved.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value

    def write(self, name, text):
        with open(os.path.join(self.dir, name), 'w') as handle:
            handle.write(text)

    def read(self, name):
        try:
            with open(os.path.join(self.dir, name)) as handle:
                return handle.read().strip()
        except OSError:
            return ''

    def flag(self, name, on=True):
        path = os.path.join(self.dir, name)
        if on:
            open(path, 'w').close()
        elif os.path.exists(path):
            os.unlink(path)

    def station(self, uuid, name, address='192.168.0.248/24'):
        self.write('state', '100 (connected)\n')
        self.write('con', name + '\n')
        self.write('uuid', uuid + '\n')
        self.write('addr', address + '\n')

    def disconnected(self):
        self.write('state', '30 (disconnected)\n')
        for name in ('con', 'uuid', 'addr'):
            self.write(name, '')

    def phone_joins(self, reached=True):
        self.write('stations', STATION_DUMP)
        self.write('neigh', '10.43.0.23 lladdr %s REACHABLE\n' % PHONE if reached else '')

    def on_rover_network(self):
        return self.read('uuid') == AP_UUID and self.read('state').startswith('100')

    def calls(self, prefix=''):
        try:
            with open(os.path.join(self.dir, 'calls')) as handle:
                lines = handle.read().splitlines()
        except OSError:
            return []
        return [line for line in lines if line.startswith(prefix)]

    def actions(self):
        """The nmcli calls that change something (not the reading ones)."""
        changing = (' connection up ', ' connection down ', ' device connect ', ' wifi rescan ')
        return [line for line in self.calls('nmcli ') if any(c in line + ' ' for c in changing)]


class ProcessCase(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix='network-mode-test-')
        self.fake = FakeNetworkManager(self.root)
        self.logs = []

    def tearDown(self):
        self.fake.close()
        shutil.rmtree(self.root, ignore_errors=True)


class ReaderWithFakeNmcli(ProcessCase):
    def reader(self):
        return nm.Reader(np.Settings(), write=self.logs.append)

    def test_station_connected(self):
        net = self.reader().read(100.0)
        self.assertEqual((net.nm, net.present, net.state, net.connection, net.rover, net.ssid,
                          net.address), (True, True, 'connected', 'PangMi', False, 'PangMi',
                                         '192.168.0.248'))
        self.assertEqual((net.profile, net.profile_uuid, net.ap_ssid), (True, AP_UUID, 'rover'))
        self.assertEqual(self.fake.calls('iw'), [])     # no station dump off the rover network

    def test_rover_network_with_a_phone(self):
        self.fake.station(AP_UUID, 'rover-ap', '10.43.0.1/24')
        reader = self.reader()
        net = reader.read(100.0)
        self.assertEqual((net.rover, net.address, net.clients, net.reachable),
                         (True, '10.43.0.1', 0, 0))
        self.fake.phone_joins(reached=False)
        net = reader.read(101.0)
        self.assertEqual((net.clients, net.reachable), (1, 0))
        self.fake.phone_joins()
        net = reader.read(102.0)
        self.assertEqual((net.clients, net.reachable), (1, 1))
        self.assertIn('iw dev wlan0 station dump', self.fake.calls('iw'))

    def test_joined_devices_that_cannot_be_read_are_not_known(self):
        self.fake.station(AP_UUID, 'rover-ap', '10.43.0.1/24')
        self.fake.phone_joins()
        self.fake.flag('iw_fails')
        net = self.reader().read(100.0)
        self.assertEqual((net.rover, net.clients, net.reachable, net.clients_known),
                         (True, 0, 0, False))
        self.assertTrue(any('joined devices not known' in line for line in self.logs))

    def test_a_station_that_is_not_authorized_is_not_joined(self):
        self.fake.station(AP_UUID, 'rover-ap', '10.43.0.1/24')
        self.fake.write('stations', STATION_DUMP.replace('authorized:\tyes', 'authorized:\tno'))
        self.assertEqual(self.reader().read(100.0).clients, 0)

    def test_networkmanager_not_running(self):
        reader = self.reader()
        reader.read(100.0)
        self.fake.flag('running', False)
        net = reader.read(101.0)
        self.assertFalse(net.nm)
        self.assertTrue(net.profile)        # the last word about the profile
        self.assertTrue(any('NetworkManager is not running' in line for line in self.logs))

    def test_card_missing(self):
        self.fake.flag('present', False)
        net = self.reader().read(100.0)
        self.assertEqual((net.nm, net.present), (True, False))

    def test_an_nmcli_without_con_uuid(self):
        self.fake.flag('no_con_uuid')
        self.fake.station(AP_UUID, 'rover-ap', '10.43.0.1/24')
        net = self.reader().read(100.0)
        self.assertTrue(net.rover)
        self.assertTrue(any('reading GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS' in line
                            for line in self.logs))

    def test_known_networks_best_first_never_the_rover_network(self):
        self.fake.disconnected()
        self.fake.write('profiles', self.fake.read('profiles') + '\n'
                        'Office\\: 2nd floor:55555555-0000-4000-8000-000000000005:'
                        '802-11-wireless:yes:10\n'
                        'Neighbour:66666666-0000-4000-8000-000000000006:802-11-wireless:no:50\n')
        self.fake.write('wifi_55555555-0000-4000-8000-000000000005',
                        '802-11-wireless.ssid:Office\\: 2nd floor\n802-11-wireless.mode:infrastructure\n')
        self.fake.write('wifi_66666666-0000-4000-8000-000000000006',
                        '802-11-wireless.ssid:Neighbour\n802-11-wireless.mode:infrastructure\n')
        self.fake.write('visible', 'PangMi:40\nPangMi:72\naohostels FREE Wifi:90\nrover:99\n'
                                   'Office\\: 2nd floor:20\nNeighbour:80\n:30\n')
        known = self.reader().read(100.0, want_networks=True).known
        self.assertEqual([(k.name, k.ssid, k.priority, k.signal) for k in known],
                         [('Office: 2nd floor', 'Office: 2nd floor', 10, 20),
                          ('aohostels FREE Wifi', 'aohostels FREE Wifi', 0, 90),
                          ('PangMi', 'PangMi', 0, 72)])

    def test_networks_in_range_are_read_only_when_wanted(self):
        self.fake.disconnected()
        self.reader().read(100.0)
        self.assertFalse(any('wifi list' in line for line in self.fake.calls()))

    def test_radio_off(self):
        self.fake.write('state', '20 (unavailable)\n')
        self.fake.write('radio', 'disabled\n')
        net = self.reader().read(100.0)
        self.assertEqual((net.state, net.radio), ('unavailable', False))

    def test_a_station_profile_named_like_the_rover_network_is_not_it(self):
        self.fake.write('wifi_' + AP_UUID, '802-11-wireless.ssid:rover\n'
                                           '802-11-wireless.mode:infrastructure\n')
        net = self.reader().read(100.0)
        self.assertFalse(net.profile)


class Parsing(unittest.TestCase):
    def test_terse_split_and_pairs(self):
        self.assertEqual(nm.split_terse('a\\:b:c\\\\d:'), ['a:b', 'c\\d', ''])
        self.assertEqual(nm.terse_pairs('GENERAL.STATE:100 (connected)\nGENERAL.CONNECTION:'
                                        'Pang\\:Mi\nIP4.ADDRESS[1]:10.0.0.2/24\n'
                                        'IP4.ADDRESS[2]:10.0.0.3/24\nGENERAL.CON-UUID:--\n'),
                         {'GENERAL.STATE': '100 (connected)', 'GENERAL.CONNECTION': 'Pang:Mi',
                          'IP4.ADDRESS': '10.0.0.2/24', 'GENERAL.CON-UUID': ''})

    def test_device_states(self):
        for text, word in (('100 (connected)', 'connected'), ('30 (disconnected)', 'disconnected'),
                           ('70 (connecting (getting IP configuration))', 'connecting'),
                           ('20 (unavailable)', 'unavailable'), ('10 (unmanaged)', 'unmanaged'),
                           ('110 (deactivating)', 'deactivating'), ('', 'unknown'),
                           ('connected', 'connected')):
            self.assertEqual(nm.device_state(text), word)

    def test_neighbours(self):
        self.assertEqual(nm.parse_neighbours(
            '10.43.0.23 lladdr F2:6E:0B:AA:BB:01 REACHABLE\n10.43.0.24 lladdr 00:11:22:33:44:55 '
            'FAILED\n10.43.0.25  INCOMPLETE\n10.43.0.26 lladdr 66:77:88:99:aa:bb STALE\n'),
            set(['f2:6e:0b:aa:bb:01', '66:77:88:99:aa:bb']))


class ExecutorWithFakeNmcli(ProcessCase):
    def finish(self, executor, now):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            result = executor.poll(now)
            if result is not None:
                return result
            time.sleep(0.01)
        self.fail('nmcli did not finish')

    def test_runs_the_command_and_reports_success(self):
        executor = nm.Executor('nmcli', self.logs.append)
        action = np.Action('start', ('--wait', '30', 'connection', 'up', 'uuid', AP_UUID,
                                     'ifname', 'wlan0'), 45.0)
        executor.start(action, 100.0)
        self.assertTrue(executor.busy)
        self.assertEqual(self.finish(executor, 100.5), (True, ''))
        self.assertFalse(executor.busy)
        self.assertTrue(self.fake.on_rover_network())
        self.assertEqual(self.fake.actions(),
                         ['nmcli --wait 30 connection up uuid %s ifname wlan0' % AP_UUID])

    def test_a_failure_says_why(self):
        self.fake.flag('fail_up_' + AP_UUID)
        executor = nm.Executor('nmcli', self.logs.append)
        executor.start(np.Action('start', ('connection', 'up', 'uuid', AP_UUID), 45.0), 100.0)
        ok, detail = self.finish(executor, 100.5)
        self.assertFalse(ok)
        self.assertIn('exit code 4: Error: Connection activation failed: (fake) refused', detail)

    def test_a_command_that_does_not_answer_is_given_up(self):
        self.fake.flag('hang_up')
        executor = nm.Executor('nmcli', self.logs.append)
        executor.start(np.Action('start', ('connection', 'up', 'uuid', AP_UUID), 45.0), 100.0)
        deadline = time.monotonic() + 5
        while len(self.fake.calls()) < 1 and time.monotonic() < deadline:
            time.sleep(0.01)
        proc = executor._proc   # pylint: disable=protected-access
        self.assertIsNone(executor.poll(144.0))
        ok, detail = executor.poll(146.0)
        self.assertFalse(ok)
        self.assertEqual(detail, 'no answer after 45 s')
        self.assertIsNotNone(proc.poll())   # the client is gone

    def test_nmcli_missing(self):
        executor = nm.Executor('/nonexistent/nmcli', self.logs.append)
        executor.start(np.Action('stop', ('connection', 'down', 'id', 'rover-ap'), 30.0), 100.0)
        ok, detail = executor.poll(100.0)
        self.assertFalse(ok)
        self.assertIn('cannot run nmcli', detail)


class Rig(object):
    """The service on a fake clock, with the fakes and its files in a
    temporary run and configuration directory."""

    def __init__(self, root, settings=None, mode=None, pending=None):
        self.run_dir = os.path.join(root, 'run')
        self.config_dir = os.path.join(root, 'etc')
        os.makedirs(self.config_dir, exist_ok=True)
        if mode is not None:
            with open(os.path.join(self.config_dir, 'mode'), 'w') as handle:
                handle.write(mode + '\n')
        if pending is not None:
            with open(os.path.join(self.config_dir, 'pending'), 'w') as handle:
                handle.write(pending)
        self.now = 5000.0
        self.wall = 1795000000
        self.logs = []
        config = nm.Config(settings or np.Settings(), self.run_dir, self.config_dir,
                           os.path.join(root, 'lock'))
        self.service = nm.Service(config, clock=lambda: self.now, wall=lambda: self.wall,
                                  write=self.logs.append)
        os.makedirs(self.run_dir, exist_ok=True)
        self.vehicle(armed=False)

    def vehicle(self, armed=False, px4=True, age=0):
        self.write_run('vehicle.state', 'updated=%d\narmed=%d\npx4_connected=%d\n'
                       % (self.wall - age, 1 if armed else 0, 1 if px4 else 0))

    def write_run(self, name, text):
        tmp = os.path.join(self.run_dir, name + '.writing')
        with open(tmp, 'w') as handle:
            handle.write(text)
        os.replace(tmp, os.path.join(self.run_dir, name))

    def request(self, mode, rid='cmd-1', age=0):
        self.write_run('network.request', 'id=%s\nmode=%s\nrequested=%d\n'
                       % (rid, mode, self.wall - age))

    def tick(self, keep_vehicle_fresh=True):
        if keep_vehicle_fresh:
            text = self.read('vehicle.state')
            if text.startswith('updated='):
                self.write_run('vehicle.state', 'updated=%d\n%s'
                               % (self.wall, text.split('\n', 1)[1]))
        self.service.tick(self.now)
        executor = self.service.executor
        if executor._proc is not None:  # pylint: disable=protected-access
            executor._proc.wait(timeout=10)     # pylint: disable=protected-access
        self.now += 1.0
        self.wall += 1

    def run(self, seconds, **kwargs):
        for _ in range(int(seconds)):
            self.tick(**kwargs)

    def read(self, name, directory=None):
        try:
            with open(os.path.join(directory or self.run_dir, name)) as handle:
                return handle.read()
        except OSError:
            return ''

    def state(self):
        text = self.read('network.state')
        return dict(line.split('=', 1) for line in text.splitlines())

    def mode_file(self):
        return self.read('mode', self.config_dir)

    def pending_file(self):
        return self.read('pending', self.config_dir)


class ServiceWithFakes(ProcessCase):
    def rig(self, **kwargs):
        return Rig(self.root, **kwargs)

    def test_auto_on_home_does_nothing_for_ten_minutes(self):
        rig = self.rig()
        rig.run(600)
        self.assertEqual(self.fake.actions(), [])
        self.assertEqual(self.fake.calls('systemctl'), [])   # never NetworkManager or the driver
        state = rig.state()
        # Rewritten on a change, else at least every 2 s.
        self.assertIn(state['updated'], (str(rig.wall - 1), str(rig.wall - 2)))
        del state['updated']
        self.assertEqual(state, {'mode': 'auto', 'active': 'home', 'ssid': 'PangMi',
                                 'address': '192.168.0.248', 'clients': '0',
                                 'detail': 'On the Wi-Fi network "PangMi".', 'revert_at': '0',
                                 'last_id': '', 'last_result': '', 'rover_ssid': 'rover'})
        mode = stat.S_IMODE(os.stat(os.path.join(rig.run_dir, 'network.state')).st_mode)
        self.assertEqual(mode, 0o644)

    def test_auto_station_lost_rover_network_after_60_s(self):
        rig = self.rig()
        rig.run(3)
        self.fake.disconnected()
        rig.run(60)
        self.assertEqual(self.fake.actions(), [])
        rig.run(2)
        self.assertEqual(self.fake.actions(),
                         ['nmcli --wait 30 connection up uuid %s ifname wlan0' % AP_UUID])
        rig.run(2)
        state = rig.state()
        self.assertEqual((state['active'], state['ssid'], state['address']),
                         ('rover', 'rover', '10.43.0.1'))
        self.assertEqual(self.fake.calls('systemctl'), [])

    def test_request_to_the_rover_network_confirmed_by_a_phone(self):
        rig = self.rig()
        rig.run(3)
        rig.request('rover', 'cmd-42')
        rig.tick()
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'network.request')))
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'network.request.taken')))
        self.assertEqual(rig.mode_file(), 'rover\n')
        self.assertIn('kind=start\nprevious=auto\nid=cmd-42\n', rig.pending_file())
        self.assertEqual(stat.S_IMODE(os.stat(os.path.join(rig.config_dir, 'mode')).st_mode),
                         0o644)
        rig.run(2)
        self.assertTrue(self.fake.on_rover_network())
        state = rig.state()
        self.assertEqual((state['active'], state['last_id'], state['last_result']),
                         ('rover', 'cmd-42', ''))
        self.assertGreater(int(state['revert_at']), rig.wall + 170)
        self.fake.phone_joins()
        rig.tick()
        rig.tick()
        state = rig.state()
        self.assertEqual((state['clients'], state['last_result'], state['revert_at']),
                         ('1', 'ok', '0'))
        self.assertEqual(rig.pending_file(), '')
        self.assertEqual(rig.mode_file(), 'rover\n')

    def test_request_to_the_rover_network_reverted_without_a_device(self):
        settings = np.Settings(join_wait_s=60.0)
        rig = self.rig(settings=settings)
        rig.request('rover')
        rig.run(70)
        self.assertEqual(rig.mode_file(), 'auto\n')
        self.assertEqual(rig.pending_file(), '')
        self.assertEqual(rig.state()['last_result'], 'reverted')
        actions = self.fake.actions()
        self.assertEqual(actions[0], 'nmcli --wait 30 connection up uuid %s ifname wlan0' % AP_UUID)
        self.assertEqual(actions[1], 'nmcli --wait 15 connection down uuid %s' % AP_UUID)

    def test_refused_while_armed(self):
        rig = self.rig()
        rig.vehicle(armed=True)
        rig.request('rover', 'cmd-7')
        rig.run(5)
        self.assertEqual(self.fake.actions(), [])
        self.assertEqual((rig.state()['last_id'], rig.state()['last_result']), ('cmd-7', 'refused'))
        self.assertEqual(rig.mode_file(), '')
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'network.request')))

    def test_request_garbage_is_removed_and_fails(self):
        rig = self.rig()
        rig.run(2)
        request = os.path.join(rig.run_dir, 'network.request')
        secret = os.path.join(self.root, 'secret')
        with open(secret, 'w') as handle:
            handle.write('mode=rover\nid=leaked\n')

        def put(data):
            with open(request, 'wb') as handle:
                handle.write(data)

        cases = [
            lambda: put(b'\xff\xfe\x00binary'),
            lambda: put(b'mode=sideways\nid=c2\n'),
            lambda: put(b'x' * 10000),
            lambda: os.symlink(secret, request),
            lambda: os.mkfifo(request),
        ]
        for make in cases:
            make()
            rig.tick()
            self.assertFalse(os.path.lexists(request), make)
            self.assertEqual(rig.state()['last_result'], 'failed')
            self.assertNotEqual(rig.state()['last_id'], 'leaked')
        self.assertEqual(self.fake.actions(), [])
        self.assertEqual(rig.mode_file(), '')
        self.assertTrue(os.path.exists(secret))

    def test_stale_request_fails(self):
        rig = self.rig()
        rig.request('rover', age=120)
        rig.tick()
        self.assertEqual(rig.state()['last_result'], 'failed')
        self.assertEqual(self.fake.actions(), [])

    def test_networkmanager_restart(self):
        rig = self.rig(settings=np.Settings(station_wait_s=20.0))
        rig.run(3)
        self.fake.flag('running', False)
        rig.run(15)
        state = rig.state()
        self.assertEqual((state['active'], state['mode']), ('none', 'auto'))
        self.assertEqual(state['detail'], "The rover's Wi-Fi is restarting.")
        self.fake.disconnected()
        self.fake.flag('running')
        rig.run(20)
        self.assertEqual(self.fake.actions(), [])
        rig.run(2)
        self.assertEqual(len(self.fake.actions()), 1)
        self.assertTrue(any('NetworkManager answers again' in line for line in rig.logs))

    def test_card_missing_then_back(self):
        rig = self.rig(mode='rover')
        rig.run(3)
        self.assertTrue(self.fake.on_rover_network())
        self.fake.flag('present', False)
        self.fake.disconnected()
        rig.run(20)
        self.assertEqual(rig.state()['active'], 'none')
        self.assertEqual(len(self.fake.actions()), 1)
        self.fake.flag('present')
        rig.run(2)
        self.assertEqual(len(self.fake.actions()), 2)
        self.assertTrue(self.fake.on_rover_network())

    def test_shutdown_leaves_the_rover_network_up_and_removes_the_state_file(self):
        rig = self.rig(mode='rover')
        rig.run(5)
        self.assertTrue(self.fake.on_rover_network())
        before = self.fake.actions()
        rig.service.shutdown()
        self.assertEqual(self.fake.actions(), before)
        self.assertTrue(self.fake.on_rover_network())
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'network.state')))

    def test_a_restart_carries_on_with_an_unconfirmed_request(self):
        settings = np.Settings(join_wait_s=60.0)
        first = self.rig(settings=settings)
        first.request('rover', 'cmd-3')
        first.run(5)
        first.service.shutdown()
        second = Rig(self.root, settings=settings)
        second.now, second.wall = first.now, first.wall
        self.assertTrue(any('request cmd-3 not confirmed yet (start, back to auto)' in line
                            for line in second.logs))
        second.run(3)
        self.assertEqual(second.state()['last_id'], 'cmd-3')
        second.run(70)
        self.assertEqual(second.mode_file(), 'auto\n')
        self.assertEqual(second.state()['last_result'], 'reverted')

    def test_mode_file_garbage_is_auto(self):
        rig = self.rig(mode='everything')
        self.assertEqual(rig.service.policy.mode, 'auto')
        self.assertTrue(any('cannot be used' in line for line in rig.logs))

    def test_a_pending_file_that_does_not_fit_is_removed(self):
        rig = self.rig(mode='home', pending='kind=start\nprevious=auto\nid=x\n')
        self.assertIsNone(rig.service.policy.watch)
        self.assertEqual(rig.pending_file(), '')

    def test_nothing_planted_in_the_run_directory_is_opened_for_writing(self):
        rig = self.rig()
        target = os.path.join(self.root, 'not-to-be-written')
        os.symlink(target, os.path.join(rig.run_dir, 'network.state.tmp'))
        os.mkfifo(os.path.join(rig.run_dir, '.network.state.tmp'))
        os.mkdir(os.path.join(rig.run_dir, 'network.state.new'))
        rig.tick()                          # a FIFO opened for writing would block here
        self.assertFalse(os.path.exists(target))
        self.assertEqual(rig.state()['active'], 'home')
        leftovers = [n for n in os.listdir(rig.run_dir) if n.startswith('.network.state.')
                     and n != '.network.state.tmp']
        self.assertEqual(leftovers, [])     # the temporary file became the state file
        # A link planted at the state file itself is replaced, not followed.
        os.unlink(os.path.join(rig.run_dir, 'network.state'))
        os.symlink(target, os.path.join(rig.run_dir, 'network.state'))
        rig.run(3)
        self.assertFalse(os.path.exists(target))
        self.assertFalse(os.path.islink(os.path.join(rig.run_dir, 'network.state')))

    def test_run_dir_is_created(self):
        rig = self.rig()
        shutil.rmtree(rig.run_dir)
        rig.tick(keep_vehicle_fresh=False)
        self.assertTrue(os.path.exists(os.path.join(rig.run_dir, 'network.state')))

    def test_lock_allows_one_service(self):
        first, second = self.rig(), self.rig()
        self.assertTrue(first.service.take_lock())
        self.assertFalse(second.service.take_lock())
        for rig in (first, second):
            os.close(rig.service._lock)     # pylint: disable=protected-access

    def test_cleanup_removes_the_state_file(self):
        rig = self.rig()
        rig.tick()
        self.assertEqual(nm.main(['--cleanup', '--run-dir', rig.run_dir]), 0)
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'network.state')))


class Settings(unittest.TestCase):
    def test_defaults(self):
        settings, notes = nm.settings_from_env({})
        self.assertEqual(settings, np.Settings())
        self.assertEqual(notes, [])

    def test_values_and_values_that_do_not_fit(self):
        settings, notes = nm.settings_from_env({
            'ROVER_NET_SSID': 'rover-7', 'ROVER_NET_JOIN_WAIT_S': '240',
            'ROVER_NET_PROBE_S': '1', 'ROVER_NET_IFACE': 'wlan0; reboot',
            'ROVER_NET_CYCLE_S': 'often'})
        self.assertEqual((settings.ssid, settings.join_wait_s), ('rover-7', 240.0))
        self.assertEqual((settings.probe_s, settings.iface, settings.cycle_s), (45.0, 'wlan0', 300.0))
        self.assertEqual(len(notes), 3)


if __name__ == '__main__':
    unittest.main()
