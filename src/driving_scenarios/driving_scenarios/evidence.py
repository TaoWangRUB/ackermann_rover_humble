"""Evidence from the session's PX4 when the runner stops a run for PX4's health or for a drive
that does not respond: PX4's work queue status, its perf counters and a backtrace of all its
threads, each written into the result directory; result.json names the files.

The PX4 command clients (px4-work_queue, px4-perf) talk to the running PX4 through its
socket (/tmp/px4-sock-0, instance 0 as the session starts it). The backtrace needs ptrace:
as the container's user that works only where the kernel allows it (Yama ptrace_scope 0);
otherwise the file holds gdb's refusal and result.json says why. No privileges are taken.
"""

import os
import subprocess
from typing import Any, Callable, Dict, List

PX4_BIN = '/px4/build/px4_sitl_default/bin'
CLIENT_TIMEOUT_S = 15.0
GDB_TIMEOUT_S = 90.0
PTRACE_REFUSED = ('ptrace: Operation not permitted', 'Could not attach to process')


def session_px4_pids(session_name: str, proc: str = '/proc') -> List[int]:
    """PIDs of processes named px4 that carry the session's marker SIM_SESSION=<name>."""
    out = []
    marker = f'SIM_SESSION={session_name}'.encode()
    for d in os.listdir(proc):
        if not d.isdigit():
            continue
        try:
            with open(os.path.join(proc, d, 'comm'), 'rb') as f:
                if f.read().strip() != b'px4':
                    continue
            with open(os.path.join(proc, d, 'environ'), 'rb') as f:
                if marker in f.read().split(b'\0'):
                    out.append(int(d))
        except OSError:
            continue
    return sorted(out)


def _ptrace_scope(proc: str) -> str:
    try:
        with open(os.path.join(proc, 'sys', 'kernel', 'yama', 'ptrace_scope')) as f:
            return f.read().strip()
    except OSError:
        return '?'


def _run_to_file(run: Callable, cmd: List[str], path: str, timeout_s: float) -> Dict[str, Any]:
    entry: Dict[str, Any] = {'file': os.path.basename(path), 'command': ' '.join(cmd)}
    try:
        p = run(cmd, capture_output=True, timeout=timeout_s)
        text = p.stdout.decode(errors='replace') + p.stderr.decode(errors='replace')
        entry['exit_code'] = p.returncode
    except subprocess.TimeoutExpired:
        text = f'no answer within {timeout_s:g} s\n'
        entry['error'] = f'timed out after {timeout_s:g} s'
    except OSError as e:
        text = f'could not run: {e}\n'
        entry['error'] = str(e)
    with open(path, 'w') as f:
        f.write(text)
    entry['text'] = text
    return entry


def collect(result_dir: str, session_name: str, run: Callable = subprocess.run, proc: str = '/proc',
            bin_dir: str = PX4_BIN) -> Dict[str, Any]:
    """Write the evidence files into result_dir; returns what result.json records per file."""
    os.makedirs(result_dir, exist_ok=True)
    out: Dict[str, Any] = {}
    for key, name, cmd in (('work_queue', 'px4_work_queue.txt', [os.path.join(bin_dir, 'px4-work_queue'), 'status']),
                           ('perf', 'px4_perf.txt', [os.path.join(bin_dir, 'px4-perf')])):
        e = _run_to_file(run, cmd, os.path.join(result_dir, name), CLIENT_TIMEOUT_S)
        e.pop('text')
        out[key] = e
    pids = session_px4_pids(session_name, proc)
    path = os.path.join(result_dir, 'px4_threads_bt.txt')
    if not pids:
        with open(path, 'w') as f:
            f.write(f'no px4 process with SIM_SESSION={session_name}\n')
        out['backtrace'] = {'file': os.path.basename(path), 'error': f'no px4 process with SIM_SESSION={session_name}'}
        return out
    e = _run_to_file(run, ['gdb', '-p', str(pids[0]), '-batch', '-ex', 'thread apply all bt'], path, GDB_TIMEOUT_S)
    e['pid'] = pids[0]
    text = e.pop('text')
    if any(s in text for s in PTRACE_REFUSED):
        e['error'] = (f'ptrace not permitted as the container user (kernel.yama.ptrace_scope '
                      f'{_ptrace_scope(proc)}): no backtrace')
    out['backtrace'] = e
    return out
