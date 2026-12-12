#!/usr/bin/env python3
"""Tests for .claude/hooks/stop_teardown.py (run: python3 .claude/hooks/tests/test_stop_teardown.py).

A fake simulator session is a `sleep` child started with
SIM_SESSION=sim_session_9x in its environment; it is killed afterwards. The
state directory is a temp XDG_RUNTIME_DIR. tmux is replaced by a fake script
on PATH (the real tmux server, which hosts another agent's sim_session_77, is
never contacted). A real sim_session_77 on this machine is still visible to
the /proc scan and has no owner file in the temp dir: that it is ignored is
itself a test.
"""

import importlib.util
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
HOOK = os.path.join(os.path.dirname(HERE), 'stop_teardown.py')
spec = importlib.util.spec_from_file_location('stop_teardown', HOOK)
st = importlib.util.module_from_spec(spec)
spec.loader.exec_module(st)


class StopHookTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='stophook_')
        self.xdg = os.path.join(self.tmp, 'xdg')
        os.makedirs(self.xdg)
        self.bin = os.path.join(self.tmp, 'bin')
        os.makedirs(self.bin)
        self.tmux_out = os.path.join(self.tmp, 'tmux_sessions')
        open(self.tmux_out, 'w').close()
        with open(os.path.join(self.bin, 'tmux'), 'w') as fh:
            fh.write('#!/bin/sh\n[ "$1" = ls ] && cat "%s"\nexit 0\n' % self.tmux_out)
        os.chmod(os.path.join(self.bin, 'tmux'), 0o755)
        self.sid = str(uuid.uuid4())
        self.children = []

    def tearDown(self):
        for p in self.children:
            p.kill()
            p.wait()
        shutil.rmtree(self.tmp, ignore_errors=True)

    # helpers
    def env(self, tmux=True):
        e = dict(os.environ)
        e['XDG_RUNTIME_DIR'] = self.xdg
        e['PATH'] = (self.bin + ':' if tmux else '') + '/usr/bin:/bin'
        if not tmux:
            e['PATH'] = os.path.join(self.tmp, 'empty')
        e.pop('ROVER_HOOK_DEBUG_LOG', None)
        return e

    def fake_session(self, n):
        env = {'SIM_SESSION': 'sim_session_%d' % n, 'PATH': '/usr/bin:/bin'}
        p = subprocess.Popen(['sleep', '300'], env=env)
        self.children.append(p)
        # wait until /proc shows its environment
        for _ in range(50):
            try:
                with open('/proc/%d/environ' % p.pid, 'rb') as fh:
                    if b'SIM_SESSION=' in fh.read():
                        break
            except OSError:
                pass
            time.sleep(0.02)
        return p

    def state_dir(self, n):
        d = os.path.join(self.xdg, 'sim_session_%d' % n)
        os.makedirs(d, exist_ok=True)
        return d

    def own(self, n, owner=None):
        with open(os.path.join(self.state_dir(n), 'owner'), 'w') as fh:
            fh.write((owner or 'claude:' + self.sid) + '\n')

    def payload(self, **kw):
        d = {"session_id": self.sid, "transcript_path": "/dev/null", "cwd": self.tmp, "permission_mode": "auto",
             "hook_event_name": "Stop", "stop_hook_active": False, "last_assistant_message": "done",
             "background_tasks": [], "session_crons": []}
        d.update(kw)
        return d

    def run_hook(self, data, tmux=True, extra=None, raw=None):
        env = self.env(tmux)
        env.update(extra or {})
        return subprocess.run([sys.executable, HOOK], input=raw if raw is not None else json.dumps(data),
                              capture_output=True, text=True, env=env, timeout=30)

    # cases
    def test_no_session(self):
        r = self.run_hook(self.payload())
        self.assertEqual((r.returncode, r.stderr), (0, ''))

    def test_mine_blocks_with_message(self):
        self.fake_session(93)
        self.own(93)
        r = self.run_hook(self.payload())
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertEqual(r.stdout, '')
        msg = r.stderr
        self.assertIn('sim_session_93 (domain 93)', msg)
        self.assertIn('./scripts/stop_sim_session.sh --domain 93', msg)
        self.assertIn('./scripts/sim_doctor.sh --preflight', msg)
        self.assertIn(os.path.join(self.xdg, 'sim_session_93', 'keep'), msg)
        self.assertIn('say in your reply that it is still running', msg)
        self.assertIn('(owner file time)', msg)
        # Claude Code treats exit 2 with "No such file"/"can't open" on stderr as a missing script
        self.assertNotIn('no such file', msg.lower())
        self.assertNotIn("can't open", msg.lower())
        sys.stdout.write('\n--- stop hook message ---\n%s\n' % msg)

    def test_session_started_from_session_env(self):
        self.fake_session(94)
        self.own(94)
        with open(os.path.join(self.state_dir(94), 'session.env'), 'w') as fh:
            fh.write('SIM_SESSION=sim_session_94\nSESSION_STARTED="2026-12-12 09:41:07"\n')
        r = self.run_hook(self.payload())
        self.assertEqual(r.returncode, 2)
        self.assertIn('at 2026-12-12 09:41:07', r.stderr)

    def test_owner_other_session(self):
        self.fake_session(95)
        self.own(95, 'claude:' + str(uuid.uuid4()))
        r = self.run_hook(self.payload())
        self.assertEqual((r.returncode, r.stderr), (0, ''))

    def test_owner_user(self):
        self.fake_session(95)
        self.own(95, 'user')
        self.assertEqual(self.run_hook(self.payload()).returncode, 0)

    def test_owner_file_missing(self):
        self.fake_session(96)
        self.state_dir(96)
        r = self.run_hook(self.payload())
        self.assertEqual((r.returncode, r.stderr), (0, ''))

    def test_owner_prefix_is_not_exact(self):
        self.fake_session(96)
        self.own(96, 'claude:%s-extra' % self.sid)
        self.assertEqual(self.run_hook(self.payload()).returncode, 0)

    def test_stop_hook_active(self):
        self.fake_session(97)
        self.own(97)
        r = self.run_hook(self.payload(stop_hook_active=True))
        self.assertEqual((r.returncode, r.stderr), (0, ''))

    def test_background_task_running(self):
        self.fake_session(97)
        self.own(97)
        tasks = [{"id": "a1", "type": "subagent", "status": "running", "description": "scenario run",
                  "agent_type": "general-purpose"}]
        r = self.run_hook(self.payload(background_tasks=tasks))
        self.assertEqual((r.returncode, r.stderr), (0, ''))

    def test_background_task_finished_does_not_count(self):
        self.fake_session(97)
        self.own(97)
        tasks = [{"id": "a1", "type": "shell", "status": "completed", "description": "x", "command": "ls"}]
        self.assertEqual(self.run_hook(self.payload(background_tasks=tasks)).returncode, 2)

    def test_background_tasks_missing_field(self):
        self.fake_session(97)
        self.own(97)
        d = self.payload()
        del d['background_tasks']
        self.assertEqual(self.run_hook(d).returncode, 2)

    def test_keep_fresh(self):
        self.fake_session(98)
        self.own(98)
        with open(os.path.join(self.state_dir(98), 'keep'), 'w') as fh:
            fh.write('user watches through the Control Center\n')
        r = self.run_hook(self.payload())
        self.assertEqual((r.returncode, r.stderr), (0, ''))

    def test_keep_13_hours_old(self):
        self.fake_session(98)
        self.own(98)
        keep = os.path.join(self.state_dir(98), 'keep')
        with open(keep, 'w') as fh:
            fh.write('old reason\n')
        old = time.time() - 13 * 3600
        os.utime(keep, (old, old))
        self.assertEqual(self.run_hook(self.payload()).returncode, 2)

    def test_bad_json(self):
        r = self.run_hook(None, raw='{not json')
        self.assertEqual(r.returncode, 0)
        self.assertIn('stop_teardown hook error (ignored)', r.stderr)

    def test_non_object_json(self):
        r = self.run_hook(None, raw='[]')
        self.assertEqual(r.returncode, 0)
        self.assertIn('error (ignored)', r.stderr)

    def test_tmux_only_session(self):
        with open(self.tmux_out, 'w') as fh:
            fh.write('main\nsim_session_99\nsim_session_x\n')
        self.own(99)
        r = self.run_hook(self.payload())
        self.assertEqual(r.returncode, 2)
        self.assertIn('sim_session_99 (domain 99)', r.stderr)

    def test_tmux_absent(self):
        self.fake_session(92)
        self.own(92)
        r = self.run_hook(self.payload(), tmux=False)
        self.assertEqual(r.returncode, 2, r.stderr)

    def test_two_sessions_one_message(self):
        self.fake_session(91)
        self.fake_session(92)
        self.own(91)
        self.own(92)
        r = self.run_hook(self.payload())
        self.assertEqual(r.returncode, 2)
        self.assertIn('--domain 91', r.stderr)
        self.assertIn('--domain 92', r.stderr)

    def test_session_gone_after_kill(self):
        p = self.fake_session(93)
        self.own(93)
        p.kill()
        p.wait()
        self.assertEqual(self.run_hook(self.payload()).returncode, 0)

    def test_real_sim_session_77_ignored(self):
        """The other agent's session on this machine has no owner file in our temp dir."""
        seen = st.scan_proc()
        r = self.run_hook(self.payload())
        self.assertEqual(r.returncode, 0)
        sys.stdout.write('\n--- /proc scan saw: %s (sim_session_77 %s) ---\n'
                         % (sorted(seen) or 'nothing', 'VISIBLE and ignored' if 'sim_session_77' in seen
                            else 'not visible right now'))

    def test_debug_log(self):
        self.fake_session(93)
        self.own(93)
        log = os.path.join(self.tmp, 'hook.log')
        self.run_hook(self.payload(), extra={'ROVER_HOOK_DEBUG_LOG': log})
        self.run_hook(None, raw='bad', extra={'ROVER_HOOK_DEBUG_LOG': log})
        with open(log) as fh:
            recs = [json.loads(line) for line in fh]
        self.assertEqual(recs[0]["hook"], "stop_teardown")
        self.assertEqual(recs[0]["output"]["exit"], 2)
        self.assertEqual(recs[0]["input"]["session_id"], self.sid)
        self.assertEqual(recs[1]["output"]["exit"], 0)
        self.assertIn("error", recs[1])

    def test_internal_error_exits_0(self):
        env = self.env()
        env['XDG_RUNTIME_DIR'] = '\0bad'  # cannot even be put into the environment
        # emulate an internal error in-process instead
        orig = st.running_sessions
        try:
            st.running_sessions = lambda: (_ for _ in ()).throw(RuntimeError('scan broke'))
            with self.assertRaises(RuntimeError):
                st.decide(self.payload(), {'XDG_RUNTIME_DIR': self.xdg})
        finally:
            st.running_sessions = orig
        # and through the process: an unreadable state root does not crash it
        os.chmod(self.xdg, 0)
        try:
            self.fake_session(93)
            r = self.run_hook(self.payload())
            self.assertEqual(r.returncode, 0)
        finally:
            os.chmod(self.xdg, 0o755)


if __name__ == '__main__':
    unittest.main(verbosity=2)
