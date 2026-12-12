#!/usr/bin/env python3
"""Tests of serial_port.sh, which finds the tty of a USB serial adapter by its
VID:PID, against a fake sysfs and /dev tree (ROVER_SYSFS_ROOT,
ROVER_DEV_ROOT) laid out as the kernel lays them out: usb-serial drivers
(ch341, cp210x) as <intf>/ttyUSBn/tty/ttyUSBn, cdc_acm as <intf>/tty/ttyACMn,
and /sys/bus/usb/devices/<name> as links into /sys/devices.

    python3 -m unittest discover -s scripts/rover_units/tests -v

Nothing here reads the real /sys or /dev or opens a port.
"""
import os
import pwd
import re
import shlex
import shutil
import stat
import subprocess
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, '..', 'serial_port.sh')
XRCE_UNIT = os.path.join(HERE, '..', '..', 'systemd', 'units', 'rover-xrce.service.in')
AS_ROOT = os.geteuid() == 0

CH340 = '1a86:7523'
CP2102 = '10c4:ea60'
PX4_ACM = '26ac:0011'


class FakeTree:
    """A fake /sys and /dev under one temporary directory."""

    def __init__(self, root):
        self.sysfs = os.path.join(root, 'sys')
        self.dev = os.path.join(root, 'dev')
        self.devices = os.path.join(self.sysfs, 'bus', 'usb', 'devices')
        os.makedirs(self.devices)
        os.makedirs(self.dev)

    def add_usb(self, name, usb_id, tty=None, acm=False, node=True, interfaces=1):
        """USB device `name` (e.g. 1-2.1.2) with id VID:PID and, if `tty` is
        given, that tty on interface 1.0 (cdc_acm layout if `acm`); `node`:
        whether /dev/<tty> exists."""
        vid, pid = usb_id.split(':')
        real = os.path.join(self.sysfs, 'devices', 'platform', 'usb1', name)
        os.makedirs(real)
        for fname, value in (('idVendor', vid), ('idProduct', pid), ('authorized', '1')):
            with open(os.path.join(real, fname), 'w') as f:
                f.write(value + '\n')
        for i in range(interfaces):
            intf = os.path.join(real, '%s:1.%d' % (name, i))
            os.makedirs(os.path.join(intf, 'ep_81'))
            if tty and i == 0:
                self.add_tty(name, tty, acm=acm, node=node, real=real)
        os.symlink(real, os.path.join(self.devices, name))
        return real

    def add_tty(self, name, tty, acm=False, node=True, real=None, interface=0):
        real = real or os.path.realpath(os.path.join(self.devices, name))
        intf = os.path.join(real, '%s:1.%d' % (name, interface))
        if acm:
            os.makedirs(os.path.join(intf, 'tty', tty))
        else:
            os.makedirs(os.path.join(intf, tty, 'tty', tty))
        if node:
            self.add_node(tty)

    def add_node(self, tty):
        open(os.path.join(self.dev, tty), 'w').close()

    def node(self, tty):
        return os.path.join(self.dev, tty)


def run(tree, *args, timeout=30):
    env = dict(os.environ, ROVER_SYSFS_ROOT=tree.sysfs, ROVER_DEV_ROOT=tree.dev)
    return subprocess.run(['bash', SCRIPT] + list(args), env=env, timeout=timeout,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True)


class SerialPortTest(unittest.TestCase):

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tree = FakeTree(self._tmp.name)
        # Hubs and devices without a tty, as on the Nano.
        self.tree.add_usb('1-2', '0bda:5411')
        self.tree.add_usb('1-2.1', '1a40:0101')
        self.tree.add_usb('1-2.1.1', '8087:0b37', interfaces=2)

    def tearDown(self):
        self._tmp.cleanup()

    def test_finds_ch340_on_ttyusb1_with_lidar_on_ttyusb0(self):
        # Enumeration put the lidar's CP2102 first: the CH340 is ttyUSB1.
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB0')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        r = run(self.tree, CH340, '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyUSB1'))
        self.assertIn('1-2.1.3', r.stderr)
        r = run(self.tree, CP2102, '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyUSB0'))

    def test_upper_case_usb_id(self):
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB0')
        r = run(self.tree, CH340.upper(), '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyUSB0'))

    def test_no_match_times_out(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB0')
        r = run(self.tree, CH340, '--timeout', '0')
        self.assertEqual(r.returncode, 1)
        self.assertEqual(r.stdout, '')
        self.assertIn('TIMEOUT', r.stderr)
        self.assertIn('no serial port of USB id %s' % CH340, r.stderr)

    def test_no_match_waits_for_the_timeout(self):
        # The script's deadline is int(uptime at start) + T and it looks once a
        # second (sleep 1 plus the look), exiting on the first look at which
        # int(uptime) >= deadline. Started in the first half of an uptime
        # second, that is the look after T sleeps: elapsed = T + T * (time of
        # one look), so between T and T + 1 (the bound below leaves 0.8 s for
        # two looks and the start). A deadline one second off either way (T - 1,
        # T + 1, or > for >=) moves the exit by a whole second and fails it.
        timeout_s = 2
        wait_until = time.monotonic() + 3
        while time.monotonic() < wait_until:
            with open('/proc/uptime') as f:
                if float(f.read().split()[0]) % 1.0 < 0.4:
                    break
            time.sleep(0.01)
        start = time.monotonic()
        r = run(self.tree, CH340, '--timeout', str(timeout_s))
        elapsed = time.monotonic() - start
        self.assertEqual(r.returncode, 1)
        self.assertIn('TIMEOUT after 2s', r.stderr)
        self.assertGreaterEqual(elapsed, timeout_s - 0.4)
        self.assertLess(elapsed, timeout_s + 0.8)

    def test_two_matches_fail_at_once_and_name_both(self):
        self.tree.add_usb('1-2.1.2', CH340, tty='ttyUSB0')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        start = time.monotonic()
        r = run(self.tree, CH340, '--timeout', '20')
        self.assertLess(time.monotonic() - start, 5.0)
        self.assertEqual(r.returncode, 1)
        self.assertEqual(r.stdout, '')
        self.assertIn('ERROR: 2 serial ports', r.stderr)
        self.assertIn('1-2.1.2 ttyUSB0', r.stderr)
        self.assertIn('1-2.1.3 ttyUSB1', r.stderr)

    def test_two_ports_of_one_device_fail(self):
        # A dual-port adapter: one USB device, two ttys.
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB0', interfaces=2)
        self.tree.add_tty('1-2.1.3', 'ttyUSB1', interface=1)
        r = run(self.tree, CH340, '--timeout', '0')
        self.assertEqual(r.returncode, 1)
        self.assertIn('ttyUSB0', r.stderr)
        self.assertIn('ttyUSB1', r.stderr)

    def test_ttyacm_device(self):
        self.tree.add_usb('1-2.2', PX4_ACM, tty='ttyACM0', acm=True)
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB0')
        r = run(self.tree, PX4_ACM, '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyACM0'))

    def test_waits_for_the_port_after_re_enumeration(self):
        # usb_reset.sh just ran: the adapter is back but its tty and node come
        # a moment later, with another number than before.
        real = self.tree.add_usb('1-2.1.3', CH340)
        env = dict(os.environ, ROVER_SYSFS_ROOT=self.tree.sysfs, ROVER_DEV_ROOT=self.tree.dev)
        proc = subprocess.Popen(['bash', SCRIPT, CH340, '--timeout', '20'], env=env,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True)
        time.sleep(1.5)
        self.tree.add_tty('1-2.1.3', 'ttyUSB1', node=False, real=real)
        time.sleep(1.5)
        self.assertIsNone(proc.poll(), 'returned before the /dev node existed')
        self.tree.add_node('ttyUSB1')
        out, err = proc.communicate(timeout=10)
        self.assertEqual(proc.returncode, 0, err)
        self.assertEqual(out.strip(), self.tree.node('ttyUSB1'))
        self.assertIn('waiting for %s' % self.tree.node('ttyUSB1'), err)

    def test_device_override_wins(self):
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        override = self.tree.node('ttyTHS1')
        open(override, 'w').close()
        r = run(self.tree, CH340, '--device=' + override, '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), override)
        self.assertIn('USB id not looked up', r.stderr)

    def test_device_override_missing_times_out(self):
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        r = run(self.tree, CH340, '--device', self.tree.node('ttyUSB7'), '--timeout', '0')
        self.assertEqual(r.returncode, 1)
        self.assertIn('TIMEOUT', r.stderr)

    def test_empty_device_means_look_up(self):
        # The unit passes --device=${ROVER_XRCE_DEVICE}, empty by default.
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB0')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        r = run(self.tree, CH340, '--device=', '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyUSB1'))

    def test_runs_command_with_the_port_last(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB0')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        r = run(self.tree, CH340, '--device=', '--timeout', '0', '--',
                'printf', '%s|', 'serial', '-b', '921600', '--dev')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout, 'serial|-b|921600|--dev|%s|' % self.tree.node('ttyUSB1'))

    def test_command_not_run_without_a_port(self):
        marker = os.path.join(self._tmp.name, 'ran')
        r = run(self.tree, CH340, '--timeout', '0', '--', 'touch', marker)
        self.assertEqual(r.returncode, 1)
        self.assertFalse(os.path.exists(marker))

    def _popen(self, *args):
        env = dict(os.environ, ROVER_SYSFS_ROOT=self.tree.sysfs, ROVER_DEV_ROOT=self.tree.dev)
        return subprocess.Popen(['bash', SCRIPT] + list(args), env=env,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True)

    @unittest.skipIf(AS_ROOT, 'root may open a node of any mode')
    def test_waits_until_the_node_is_readable_and_writable(self):
        # devtmpfs creates /dev/ttyUSBn root 0600; udev makes it dialout 0660
        # a moment later. Opening it before then fails with "Permission denied".
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        node = self.tree.node('ttyUSB1')
        os.chmod(node, 0)
        proc = self._popen(CH340, '--device=', '--timeout', '20')
        time.sleep(1.5)
        self.assertIsNone(proc.poll(), 'returned a node it cannot open')
        os.chmod(node, 0o660)
        out, err = proc.communicate(timeout=10)
        self.assertEqual(proc.returncode, 0, err)
        self.assertEqual(out.strip(), node)
        self.assertIn('waiting until %s may read and write it' % pwd.getpwuid(os.geteuid()).pw_name, err)
        self.assertIn('(now ----------', err)

    @unittest.skipIf(AS_ROOT, 'root may open a node of any mode')
    def test_node_never_accessible_times_out_naming_the_permission(self):
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        os.chmod(self.tree.node('ttyUSB1'), 0o440)
        r = run(self.tree, CH340, '--timeout', '1', '--', 'true')
        self.assertEqual(r.returncode, 1)
        self.assertEqual(r.stdout, '')
        self.assertIn('TIMEOUT after 1s: %s is there, waiting until' % self.tree.node('ttyUSB1'), r.stderr)
        self.assertIn('may read and write it (now -r--r-----', r.stderr)

    @unittest.skipIf(AS_ROOT, 'root may open a node of any mode')
    def test_device_override_link_waits_for_its_target(self):
        # /dev/rover-px4 (udev name, a link) -> ttyUSB1, whose mode is tested.
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        target = self.tree.node('ttyUSB1')
        link = self.tree.node('rover-px4')
        os.symlink('ttyUSB1', link)
        os.chmod(target, stat.S_IWUSR)  # write-only: not readable
        proc = self._popen(CH340, '--device=' + link, '--timeout', '20')
        time.sleep(1.5)
        self.assertIsNone(proc.poll(), 'returned a link whose target it cannot read')
        os.chmod(target, 0o660)
        out, err = proc.communicate(timeout=10)
        self.assertEqual(proc.returncode, 0, err)
        self.assertEqual(out.strip(), link)
        self.assertIn('%s is there, waiting until' % link, err)
        self.assertIn('using %s as set' % link, err)

    @unittest.skipIf(AS_ROOT, 'root may open a node of any mode')
    def test_device_override_never_accessible_times_out(self):
        override = self.tree.node('ttyTHS1')
        open(override, 'w').close()
        os.chmod(override, 0o400)
        r = run(self.tree, CH340, '--device=' + override, '--timeout', '0')
        self.assertEqual(r.returncode, 1)
        self.assertIn('TIMEOUT', r.stderr)
        self.assertIn('may read and write it', r.stderr)

    def test_bad_arguments(self):
        self.assertEqual(run(self.tree, '--timeout', '0').returncode, 2)
        self.assertEqual(run(self.tree, 'ttyUSB0', '--timeout', '0').returncode, 2)
        self.assertEqual(run(self.tree, CH340, '--timeout', 'x').returncode, 2)
        self.assertEqual(run(self.tree, CP2102, '--name', '../etc/x', '--timeout', '0').returncode, 2)
        self.assertEqual(run(self.tree, CP2102, '--name=a/b', '--timeout', '0').returncode, 2)

    # --name: a udev name such as /dev/rover-lidar when it is there.
    def test_name_is_used_when_it_exists(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        link = self.tree.node('rover-lidar')
        os.symlink('ttyUSB1', link)
        r = run(self.tree, CP2102, '--name', 'rover-lidar', '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), link)
        self.assertIn('its udev name', r.stderr)

    def test_name_missing_falls_back_to_the_usb_id(self):
        # A board without the udev rule: the tty of the USB id, as before.
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB0')
        r = run(self.tree, CP2102, '--name=rover-lidar', '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyUSB1'))

    def test_name_beats_two_adapters_of_one_usb_id(self):
        # Two CP210x: the USB id alone cannot tell them apart, the udev name can.
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB0')
        self.tree.add_usb('1-2.1.3', CP2102, tty='ttyUSB1')
        self.assertEqual(run(self.tree, CP2102, '--timeout', '0').returncode, 1)
        os.symlink('ttyUSB1', self.tree.node('rover-lidar'))
        r = run(self.tree, CP2102, '--name=rover-lidar', '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('rover-lidar'))

    def test_device_setting_beats_the_name(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        os.symlink('ttyUSB1', self.tree.node('rover-lidar'))
        override = self.tree.node('ttyTHS2')
        open(override, 'w').close()
        r = run(self.tree, CP2102, '--device=' + override, '--name=rover-lidar', '--timeout', '0')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), override)

    @unittest.skipIf(AS_ROOT, 'root may open a node of any mode')
    def test_name_waits_until_its_target_opens(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        target = self.tree.node('ttyUSB1')
        os.symlink('ttyUSB1', self.tree.node('rover-lidar'))
        os.chmod(target, 0)
        proc = self._popen(CP2102, '--name=rover-lidar', '--timeout', '20')
        time.sleep(1.5)
        self.assertIsNone(proc.poll(), 'returned a name whose target it cannot open')
        os.chmod(target, 0o660)
        out, err = proc.communicate(timeout=10)
        self.assertEqual(proc.returncode, 0, err)
        self.assertEqual(out.strip(), self.tree.node('rover-lidar'))

    # --arg-prefix: the port as name:=value.
    def test_arg_prefix_joins_the_port_to_the_last_argument(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        r = run(self.tree, CP2102, '--timeout', '0', '--arg-prefix=serial_port:=', '--',
                'printf', '%s|', '-p')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout, '-p|serial_port:=%s|' % self.tree.node('ttyUSB1'))

    def test_arg_prefix_without_a_command_prints_the_bare_node(self):
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        r = run(self.tree, CP2102, '--timeout', '0', '--arg-prefix', 'serial_port:=')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), self.tree.node('ttyUSB1'))


def unit_exec_start(path):
    """ExecStart= and Environment= of a unit file: (argv words, {name: default})."""
    exec_start, env = None, {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith('ExecStart='):
                exec_start = line[len('ExecStart='):]
            elif line.startswith('Environment='):
                for word in shlex.split(line[len('Environment='):]):
                    name, _, value = word.partition('=')
                    env[name] = value
    return shlex.split(exec_start), env


def systemd_expand(words, env):
    """${NAME} as systemd expands it in Exec lines: the value in place, inside
    the word, not split (the unit uses only ${NAME}, not $NAME)."""
    return [re.sub(r'\$\{(\w+)\}', lambda m: env.get(m.group(1), ''), w) for w in words]


class XrceUnitExecStartTest(unittest.TestCase):
    """rover-xrce.service.in's own ExecStart, as systemd would run it, with
    @REPO@ a scratch repo: serial_port.sh copied, unit_exec.sh a stub that
    prints its arguments one per line."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tree = FakeTree(os.path.join(self._tmp.name, 'fake'))
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB0')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB1')
        self.repo = os.path.join(self._tmp.name, 'repo')
        units = os.path.join(self.repo, 'scripts', 'rover_units')
        os.makedirs(units)
        shutil.copy(SCRIPT, os.path.join(units, 'serial_port.sh'))
        for name in ('unit_exec.sh', 'wait_for.sh'):
            stub = os.path.join(units, name)
            with open(stub, 'w') as f:
                f.write('#!/usr/bin/env bash\nprintf \'%s\\n\' "$@"\n')
            os.chmod(stub, 0o755)
        os.chmod(os.path.join(units, 'serial_port.sh'), 0o755)

    def tearDown(self):
        self._tmp.cleanup()

    def run_unit(self, **settings):
        """settings: what /etc/default/rover-stack would set (over Environment=)."""
        words, env = unit_exec_start(XRCE_UNIT)
        env.update(settings)
        words = [w.replace('@REPO@', self.repo) for w in words]
        argv = systemd_expand(words, env)
        proc_env = dict(os.environ, ROVER_SYSFS_ROOT=self.tree.sysfs, ROVER_DEV_ROOT=self.tree.dev, **env)
        return subprocess.run(argv, env=proc_env, timeout=30, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, universal_newlines=True)

    def expected(self, dev):
        return ['xrce', '--', 'env', 'LD_LIBRARY_PATH=/opt/microxrce/lib',
                '/opt/microxrce/bin/MicroXRCEAgent', 'serial', '-b', '921600', '--dev', dev]

    def test_defaults_find_the_ch340_on_ttyusb1(self):
        words, env = unit_exec_start(XRCE_UNIT)
        self.assertEqual(env.get('ROVER_XRCE_DEVICE'), '')
        self.assertEqual(env.get('ROVER_XRCE_USB_ID'), CH340)
        self.assertEqual(env.get('ROVER_XRCE_BAUD'), '921600')
        r = self.run_unit()
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), self.expected(self.tree.node('ttyUSB1')))

    def test_device_setting_is_the_port(self):
        link = self.tree.node('rover-px4')
        os.symlink('ttyUSB1', link)
        r = self.run_unit(ROVER_XRCE_DEVICE=link)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), self.expected(link))
        self.assertIn('USB id not looked up', r.stderr)

    def test_baud_setting_reaches_the_agent(self):
        r = self.run_unit(ROVER_XRCE_BAUD='1000000')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines()[-4:],
                         ['-b', '1000000', '--dev', self.tree.node('ttyUSB1')])


LIDAR_UNIT = os.path.join(HERE, '..', '..', 'systemd', 'units', 'rover-lidar.service.in')


def unit_lines(path, key):
    """Every `key=` line of a unit file, its value, in order."""
    with open(path) as f:
        return [line.strip()[len(key) + 1:] for line in f if line.strip().startswith(key + '=')]


def systemd_words(line, env):
    """A unit's command line as systemd runs it: split into words, ${NAME}
    replaced by its value inside the word (one word even when empty), $$
    turned into $."""
    words = shlex.split(line)
    words = [re.sub(r'\$\{(\w+)\}', lambda m: env.get(m.group(1), ''), w) for w in words]
    return [w.replace('$$', '$') for w in words]


class LidarUnitTest(unittest.TestCase):
    """rover-lidar.service.in's own command lines, as systemd would run them,
    with @REPO@ a scratch repo: serial_port.sh copied, unit_exec.sh a stub
    that prints its arguments one per line."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tree = FakeTree(os.path.join(self._tmp.name, 'fake'))
        # The Nano's hub: the RPLidar's CP2102 and the PX4 link's CH340.
        self.tree.add_usb('1-2.1.2', CP2102, tty='ttyUSB1')
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB0')
        self.repo = os.path.join(self._tmp.name, 'repo')
        units = os.path.join(self.repo, 'scripts', 'rover_units')
        os.makedirs(units)
        shutil.copy(SCRIPT, os.path.join(units, 'serial_port.sh'))
        for name in ('unit_exec.sh', 'wait_for.sh'):
            stub = os.path.join(units, name)
            with open(stub, 'w') as f:
                f.write('#!/usr/bin/env bash\nprintf \'%s\\n\' "$@"\n')
            os.chmod(stub, 0o755)
        os.chmod(os.path.join(units, 'serial_port.sh'), 0o755)
        self.env = {}
        for line in unit_lines(LIDAR_UNIT, 'Environment'):
            for word in shlex.split(line):
                name, _, value = word.partition('=')
                self.env[name] = value

    def tearDown(self):
        self._tmp.cleanup()

    def run_line(self, line, **settings):
        env = dict(self.env, **settings)
        argv = systemd_words(line.replace('@REPO@', self.repo), env)
        proc_env = dict(os.environ, ROVER_SYSFS_ROOT=self.tree.sysfs,
                        ROVER_DEV_ROOT=self.tree.dev, **env)
        return subprocess.run(argv, env=proc_env, timeout=30, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, universal_newlines=True)

    def run_start(self, **settings):
        (line,) = unit_lines(LIDAR_UNIT, 'ExecStart')
        return self.run_line(line, **settings)

    def driver_args(self, port, baud='115200', standby='true'):
        return ['lidar', '--', 'ros2', 'run', 'rplidar_ros', 'rplidar_composition', '--ros-args',
                '-p', 'frame_id:=rplidar_link', '-p', 'topic_name:=/rplidar/scan',
                '-p', 'serial_baudrate:=' + baud, '-p', 'angle_compensate:=true',
                '-p', 'auto_standby:=' + standby, '-p', 'serial_port:=' + port]

    def test_off_by_default(self):
        self.assertEqual(self.env['ROVER_LIDAR'], 'none')
        self.assertEqual(self.env['ROVER_LIDAR_USB_ID'], CP2102)
        self.assertEqual(self.env['ROVER_LIDAR_DEVICE'], '')
        self.assertEqual(self.env['ROVER_LIDAR_BAUD'], '115200')
        self.assertEqual(self.env['ROVER_LIDAR_STANDBY'], 'true')

    def test_refuses_unless_rplidar_with_the_exit_status_not_retried(self):
        # The refusal is in ExecStart: systemd applies RestartPreventExitStatus=
        # to the main process only (a failed ExecStartPre is retried).
        for value in ('none', '', 'RPLIDAR', 'rplidar '):
            r = self.run_start(ROVER_LIDAR=value)
            self.assertEqual(r.returncode, 78, value)
            self.assertIn('ROVER_LIDAR=%s, not rplidar' % value, r.stdout)
            self.assertNotIn('rplidar_composition', r.stdout)   # the driver never ran
        self.assertEqual(unit_lines(LIDAR_UNIT, 'RestartPreventExitStatus'), ['78'])
        self.assertEqual(unit_lines(LIDAR_UNIT, 'Restart'), ['on-failure'])

    def test_device_wait_only_where_the_lidar_is_on(self):
        (pre,) = unit_lines(LIDAR_UNIT, 'ExecStartPre')
        for value in ('none', '', 'rplidar '):
            r = self.run_line(pre, ROVER_LIDAR=value)
            self.assertEqual((r.returncode, r.stdout), (0, ''), value)   # passes at once
        r = self.run_line(pre, ROVER_LIDAR='rplidar')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), ['usb', 'lidar=' + CP2102, '--timeout', '0'])

    def test_not_ordered_after_the_cameras(self):
        # A camera that is not plugged in waits for its device without a time
        # limit; the lidar must not wait with it.
        self.assertEqual(unit_lines(LIDAR_UNIT, 'After'), ['rover-container.service'])

    def test_finds_the_cp2102_by_usb_id_without_the_udev_name(self):
        r = self.run_start(ROVER_LIDAR='rplidar')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), self.driver_args(self.tree.node('ttyUSB1')))

    def test_uses_the_udev_name_when_there(self):
        os.symlink('ttyUSB1', self.tree.node('rover-lidar'))
        r = self.run_start(ROVER_LIDAR='rplidar')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), self.driver_args(self.tree.node('rover-lidar')))

    def test_settings_reach_the_driver(self):
        override = self.tree.node('ttyTHS2')
        open(override, 'w').close()
        r = self.run_start(ROVER_LIDAR='rplidar', ROVER_LIDAR_DEVICE=override,
                           ROVER_LIDAR_BAUD='256000', ROVER_LIDAR_STANDBY='false')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(),
                         self.driver_args(override, baud='256000', standby='false'))

    def test_no_lidar_adapter_fails_without_starting_the_driver(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tree = FakeTree(tmp.name)
        self.tree.add_usb('1-2.1.3', CH340, tty='ttyUSB0')
        (line,) = unit_lines(LIDAR_UNIT, 'ExecStart')
        self.assertIn('--timeout 20', line)
        r = self.run_line(line.replace('--timeout 20', '--timeout 0'), ROVER_LIDAR='rplidar')
        self.assertEqual(r.returncode, 1)
        self.assertEqual(r.stdout, '')

    def test_started_means_a_scan_arrived_on_its_own_topic(self):
        (post,) = unit_lines(LIDAR_UNIT, 'ExecStartPost')
        self.assertIn('wait_for.sh topic /rplidar/scan sensor_msgs/msg/LaserScan', post)
        with open(LIDAR_UNIT) as f:
            text = f.read()
        # Never the /scan that SLAM and Nav2 take from the depth camera.
        self.assertNotRegex(text, r'topic_name:=/?scan\b')
        self.assertIn('WantedBy=rover-stack.target', text)
        self.assertIn('Restart=on-failure', text)


if __name__ == '__main__':
    unittest.main()
