#!/usr/bin/env python3
"""Tests of scripts/install_rover_service.sh (units mode): which units it
enables in rover-stack.target. The optional lidar unit (rover-lidar) is
installed on every board and enabled only with ROVER_LIDAR=rplidar in the
settings file; every other unit is always enabled.

The installer runs for real, with its files under a scratch root
(ROVER_INSTALL_ROOT) and fakes of sudo, systemctl, docker, tmux, loginctl,
journalctl and systemd-tmpfiles first on PATH. The fake systemctl records its
calls and keeps "enabled" as files. Nothing touches the real system.

    python3 -m unittest discover -s scripts/rover_units/tests -v
"""
import os
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
INSTALLER = os.path.normpath(os.path.join(HERE, '..', '..', 'install_rover_service.sh'))
UNITS_DIR = os.path.normpath(os.path.join(HERE, '..', '..', 'systemd', 'units'))
LIDAR = 'rover-lidar.service'

FAKE_SYSTEMCTL = r'''#!/usr/bin/env bash
state="${FAKE_STATE:?}"
echo "$*" >> "${state}/systemctl.log"
case "$1" in
    --version) echo "systemd 255 (255.4-1ubuntu8)"; exit 0 ;;
    is-enabled) [[ -e "${state}/enabled/$2" ]] && { echo enabled; exit 0; }; echo disabled; exit 1 ;;
    is-active) shift; [[ "$1" == --quiet ]] && shift; [[ -e "${state}/active/$1" ]] ;;
    enable) shift; for u in "$@"; do touch "${state}/enabled/${u}"; done ;;
    disable) shift; [[ "$1" == --now ]] && shift
             for u in "$@"; do rm -f "${state}/enabled/${u}" "${state}/active/${u}"; done ;;
    *) exit 0 ;;
esac
'''


def write_exe(path, text):
    with open(path, 'w') as f:
        f.write(text)
    os.chmod(path, 0o755)


class InstallerTest(unittest.TestCase):

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        tmp = self._tmp.name
        self.root = os.path.join(tmp, 'root')
        self.state = os.path.join(tmp, 'state')
        self.bin = os.path.join(tmp, 'bin')
        # The folders a system has; the installer makes the drop-in folders.
        for d in (os.path.join(self.root, 'etc', 'systemd', 'system'),
                  os.path.join(self.root, 'etc', 'default'),
                  os.path.join(self.state, 'enabled'),
                  os.path.join(self.state, 'active'), self.bin):
            os.makedirs(d)
        write_exe(os.path.join(self.bin, 'systemctl'), FAKE_SYSTEMCTL)
        write_exe(os.path.join(self.bin, 'sudo'), '#!/usr/bin/env bash\nexec "$@"\n')
        for name in ('docker', 'tmux', 'loginctl', 'journalctl', 'systemd-tmpfiles'):
            write_exe(os.path.join(self.bin, name), '#!/usr/bin/env bash\nexit 0\n')
        self.defaults = os.path.join(self.root, 'etc', 'default', 'rover-stack')

    def tearDown(self):
        self._tmp.cleanup()

    def settings(self, text):
        os.makedirs(os.path.dirname(self.defaults), exist_ok=True)
        with open(self.defaults, 'w') as f:
            f.write('ROVER_BROKER_HOST=127.0.0.1\n' + text)

    def install(self, *args):
        env = dict(os.environ, PATH=self.bin + os.pathsep + os.environ['PATH'],
                   ROVER_INSTALL_ROOT=self.root, FAKE_STATE=self.state)
        env.pop('SUDO_USER', None)
        r = subprocess.run(['bash', INSTALLER] + list(args), env=env, timeout=60,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           universal_newlines=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        return r

    def calls(self, verb):
        with open(os.path.join(self.state, 'systemctl.log')) as f:
            return [line.split() for line in f if line.split()[:1] == [verb]]

    def component_disables(self):
        """disable calls on the units of the target (units mode always
        disables the tmux mode's rover-stack.service, as before)."""
        return [c for c in self.calls('disable') if c[-1] != 'rover-stack.service']

    def enabled(self):
        return sorted(os.listdir(os.path.join(self.state, 'enabled')))

    def components(self):
        return sorted(f[:-len('.in')] for f in os.listdir(UNITS_DIR)
                      if f.endswith('.service.in'))

    def assert_unit_files_installed(self):
        installed = os.listdir(os.path.join(self.root, 'etc', 'systemd', 'system'))
        for unit in self.components():
            self.assertIn(unit, installed)
        with open(os.path.join(self.root, 'etc', 'systemd', 'system', LIDAR)) as f:
            text = f.read()
        self.assertNotIn('@REPO@', text)
        self.assertNotIn('@USER@', text)

    def test_the_lidar_unit_exists_and_is_in_the_target(self):
        self.assertIn(LIDAR, self.components())

    def test_fresh_board_lidar_installed_but_off(self):
        r = self.install('--broker-host=10.0.0.1')
        self.assert_unit_files_installed()
        others = [u for u in self.components() if u != LIDAR]
        self.assertEqual(self.enabled(), sorted(['rover-stack.target'] + others))
        self.assertEqual(self.component_disables(), [])
        self.assertIn('off by their setting: %s' % LIDAR, r.stdout)
        with open(self.defaults) as f:
            text = f.read()
        self.assertIn('#ROVER_LIDAR=none', text)
        self.assertNotIn('\nROVER_LIDAR=', text)

    def test_unset_setting_enables_the_same_units_as_before_the_lidar(self):
        # Every unit that existed before the lidar unit is enabled, as before.
        self.settings('ROVER_XRCE_DEVICE=/dev/rover-px4\n')
        self.install()
        (enable,) = self.calls('enable')
        self.assertEqual(sorted(enable[1:]),
                         sorted(['rover-stack.target'] + [u for u in self.components() if u != LIDAR]))

    def test_rplidar_enables_the_lidar(self):
        self.settings('ROVER_LIDAR=rplidar\n')
        r = self.install()
        self.assertIn(LIDAR, self.enabled())
        self.assertEqual(sorted(self.enabled()), sorted(['rover-stack.target'] + self.components()))
        self.assertNotIn('off by their setting', r.stdout)

    def test_quoted_value_and_last_line_win(self):
        self.settings('ROVER_LIDAR=none\nROVER_LIDAR="rplidar"\n')
        self.install()
        self.assertIn(LIDAR, self.enabled())
        self.settings('ROVER_LIDAR=rplidar\n#ROVER_LIDAR=none\nROVER_LIDAR=none\n')
        self.install()
        self.assertNotIn(LIDAR, self.enabled())

    def test_value_read_as_systemd_reads_the_file(self):
        # systemd's EnvironmentFile= (checked on systemd 237): blanks around
        # the value and one pair of surrounding quotes go; a quote inside the
        # value and a blank inside quotes stay. An unclosed quote ('"rplidar')
        # is empty to systemd and kept as it is here: off either way.
        on = ('rplidar   ', '  rplidar', "'rplidar'", ' "rplidar"  ', '"rplidar"\t')
        off = ('"rplidar "', 'rpli"dar"', 'rplidar"', '"rplidar')
        for value in on + off:
            self.settings('ROVER_LIDAR=%s\n' % value)
            self.install()
            if value in on:
                self.assertIn(LIDAR, self.enabled(), repr(value))
            else:
                self.assertNotIn(LIDAR, self.enabled(), repr(value))

    def test_other_values_leave_it_off(self):
        for value in ('none', '', 'RPLidar', 'yes', 'true'):
            self.settings('ROVER_LIDAR=%s\n' % value)
            self.install()
            self.assertNotIn(LIDAR, self.enabled(), value)

    def test_switching_off_disables_and_stops_it(self):
        self.settings('ROVER_LIDAR=rplidar\n')
        self.install()
        open(os.path.join(self.state, 'active', LIDAR), 'w').close()
        self.settings('ROVER_LIDAR=none\n')
        r = self.install()
        self.assertIn(['disable', '--now', LIDAR], self.calls('disable'))
        self.assertNotIn(LIDAR, self.enabled())
        self.assertIn('%s: off by its setting' % LIDAR, r.stdout)
        # Still installed: switching it on again needs only the setting.
        self.assert_unit_files_installed()

    def test_running_by_hand_while_off_is_stopped(self):
        self.settings('')
        open(os.path.join(self.state, 'active', LIDAR), 'w').close()
        self.install()
        self.assertIn(['disable', '--now', LIDAR], self.calls('disable'))

    def test_no_other_unit_is_ever_disabled(self):
        self.settings('ROVER_LIDAR=rplidar\n')
        self.install()
        self.settings('')
        self.install()
        for call in self.component_disables():
            self.assertEqual(call[-1], LIDAR, call)


if __name__ == '__main__':
    unittest.main()
