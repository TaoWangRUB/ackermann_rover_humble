#!/usr/bin/env python3
"""stop_teardown.py: Stop hook. A turn must not end while a simulator session
that THIS Claude Code session started is still running with nobody using it.

Wired in .claude/settings.json as a Stop hook (the main agent's turn end;
subagents fire SubagentStop, which this hook is not wired to).

Decision, in order:
  1. stop_hook_active is true                      -> exit 0 (no loops)
  2. running sessions = the distinct sim_session_<n> names found as
     SIM_SESSION=sim_session_<n> in /proc/<pid>/environ of this user's
     processes (unreadable ones skipped), plus tmux sessions named
     sim_session_<n> (`tmux ls -F '#{session_name}'`, errors ignored)
  3. a session is "mine" when ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<n>/owner
     contains exactly `claude:<session_id>` (session_id from the hook input;
     scripts/start_sim_session.sh writes `claude:$CLAUDE_CODE_SESSION_ID` or
     `user`). No owner file or another owner: not mine.
  4. none mine                                      -> exit 0
  5. background_tasks has an entry still running    -> exit 0 (an agent or a
     background command may be using the session; the turn ends only to wait)
  6. <state dir>/keep exists and is younger than 12 h -> exit 0
  7. otherwise exit 2 with one message on stderr: which session, since when,
     and the two ways out (stop it, or write the reason into keep and say in
     the reply that it still runs and how to stop it).
Any internal error: exit 0 with the error on stderr (never trap a session in
a broken hook).

Environment: ROVER_HOOK_DEBUG_LOG=<file> appends one JSON line per call.
CLI: `python3 .claude/hooks/stop_teardown.py --list [SESSION_ID]` prints the
sessions found and their owner, and what the hook would decide.
"""

import json
import os
import re
import shutil
import subprocess
import sys
import time

SESSION_RE = re.compile(rb'(?:^|\x00)SIM_SESSION=(sim_session_(\d+))(?:\x00|$)')
KEEP_MAX_AGE = 12 * 3600
# background_tasks entries are documented as in-flight tasks with a free-form
# `status`; anything not clearly finished counts as running.
FINISHED = {'completed', 'complete', 'done', 'finished', 'succeeded', 'success', 'failed', 'failure', 'error',
            'errored', 'killed', 'stopped', 'cancelled', 'canceled', 'terminated', 'exited', 'timeout',
            'timed_out'}


def state_root(environ):
    return environ.get('XDG_RUNTIME_DIR') or '/tmp'


def scan_proc():
    found = set()
    uid = os.getuid()
    try:
        pids = [p for p in os.listdir('/proc') if p.isdigit()]
    except OSError:
        return found
    for pid in pids:
        try:
            if os.stat('/proc/' + pid).st_uid != uid:
                continue
            with open('/proc/%s/environ' % pid, 'rb') as fh:
                data = fh.read()
        except (OSError, ValueError):
            continue
        for m in SESSION_RE.finditer(data):
            found.add(m.group(1).decode())
    return found


def scan_tmux():
    found = set()
    exe = shutil.which('tmux')
    if not exe:
        return found
    try:
        r = subprocess.run([exe, 'ls', '-F', '#{session_name}'], capture_output=True, text=True, timeout=3)
        for line in r.stdout.splitlines():
            if re.fullmatch(r'sim_session_\d+', line.strip()):
                found.add(line.strip())
    except (OSError, subprocess.SubprocessError):
        pass
    return found


def running_sessions():
    return sorted(scan_proc() | scan_tmux(), key=lambda s: int(s.rsplit('_', 1)[1]))


def owner_of(name, environ):
    path = os.path.join(state_root(environ), name, 'owner')
    try:
        with open(path) as fh:
            return fh.read().strip(), os.path.getmtime(path)
    except OSError:
        return None, None


def started_at(name, environ, owner_mtime):
    env_file = os.path.join(state_root(environ), name, 'session.env')
    try:
        with open(env_file) as fh:
            for line in fh:
                line = line.strip()
                if line.startswith('export '):
                    line = line[7:]
                if line.startswith('SESSION_STARTED='):
                    return line.split('=', 1)[1].strip().strip('"\'')
    except OSError:
        pass
    if owner_mtime:
        return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(owner_mtime)) + ' (owner file time)'
    return 'unknown'


def keep_fresh(name, environ, now=None):
    path = os.path.join(state_root(environ), name, 'keep')
    try:
        age = (now or time.time()) - os.path.getmtime(path)
    except OSError:
        return False
    return age < KEEP_MAX_AGE


def task_running(tasks):
    if not isinstance(tasks, list):
        return False
    for t in tasks:
        if not isinstance(t, dict):
            continue
        status = str(t.get('status', '')).strip().lower()
        if status not in FINISHED:
            return True
    return False


def message(mine, environ):
    root = state_root(environ)
    parts = []
    for name, started in mine:
        n = name.rsplit('_', 1)[1]
        sdir = os.path.join(root, name)
        parts.append(
            "Simulator session %s (domain %s), started by this Claude session at %s, is still running and no "
            "background task of yours is using it. Before you end the turn, either stop it with "
            "`./scripts/stop_sim_session.sh --domain %s` and confirm with `./scripts/sim_doctor.sh --preflight`, "
            "or, if it has to stay up (the user is watching through the Control Center, or the work goes on in "
            "the next turn), write the reason into %s/keep and say in your reply that it is still running and how "
            "to stop it (`./scripts/stop_sim_session.sh --domain %s`)." % (name, n, started, n, sdir, n))
    return '\n'.join(parts)


def decide(data, environ=None, sessions=None):
    """Returns (exit_code, stderr_message)."""
    environ = os.environ if environ is None else environ
    if not isinstance(data, dict):
        raise ValueError('hook input is not a JSON object')
    if data.get('stop_hook_active') is True:
        return 0, ''
    sid = data.get('session_id')
    if not sid:
        return 0, ''
    if sessions is None:
        sessions = running_sessions()
    mine = []
    for name in sessions:
        owner, mtime = owner_of(name, environ)
        if owner == 'claude:%s' % sid:
            mine.append((name, mtime))
    if not mine:
        return 0, ''
    if task_running(data.get('background_tasks')):
        return 0, ''
    mine = [(n, m) for n, m in mine if not keep_fresh(n, environ)]
    if not mine:
        return 0, ''
    return 2, message([(n, started_at(n, environ, m)) for n, m in mine], environ)


def debug_log(environ, raw, code, msg, err=None):
    path = environ.get('ROVER_HOOK_DEBUG_LOG')
    if not path:
        return
    try:
        try:
            inp = json.loads(raw)
        except Exception:
            inp = raw
        rec = {"time": time.strftime('%Y-%m-%dT%H:%M:%S%z'), "hook": "stop_teardown", "input": inp,
               "output": {"exit": code, "stderr": msg}}
        if err:
            rec["error"] = err
        with open(path, 'a') as fh:
            fh.write(json.dumps(rec) + '\n')
    except Exception:
        pass


def cli(argv):
    if argv[0] != '--list':
        print('usage: stop_teardown.py [--list [SESSION_ID]]  (hook: JSON on stdin)', file=sys.stderr)
        return 2
    sid = argv[1] if len(argv) > 1 else os.environ.get('CLAUDE_CODE_SESSION_ID', '')
    print('state dir: %s   session id: %s' % (state_root(os.environ), sid or '(none)'))
    sessions = running_sessions()
    if not sessions:
        print('no sim_session_<n> running')
    for name in sessions:
        owner, _ = owner_of(name, os.environ)
        print('%s  owner=%s  keep=%s' % (name, owner if owner is not None else '(no owner file)',
                                         'fresh' if keep_fresh(name, os.environ) else 'no'))
    code, msg = decide({'session_id': sid, 'background_tasks': []}, sessions=sessions)
    print('decision: exit %d%s' % (code, ('\n' + msg) if msg else ''))
    return 0


def main():
    if len(sys.argv) > 1:
        return cli(sys.argv[1:])
    raw = ''
    code, msg, err = 0, '', None
    try:
        raw = sys.stdin.read()
        code, msg = decide(json.loads(raw))
    except BaseException as e:  # noqa: BLE001 - never trap a session in a broken hook
        err = '%s: %s' % (type(e).__name__, e)
        code, msg = 0, 'stop_teardown hook error (ignored): ' + err
    debug_log(os.environ, raw, code, msg, err)
    if msg:
        sys.stderr.write(msg + '\n')
    return code


if __name__ == '__main__':
    try:
        rc = main()
    except BaseException as e:  # noqa: BLE001
        sys.stderr.write('stop_teardown hook error (ignored): %s\n' % e)
        rc = 0
    sys.exit(rc)
