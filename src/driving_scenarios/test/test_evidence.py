"""PX4 evidence when a PX4 watch stops a run: which process is the session's PX4, what is written
into the result directory, and what result.json says when a command does not work."""

import json
import os
import subprocess

from driving_scenarios import evidence


def fake_proc(tmp_path, scope='1'):
    """A /proc with the session's px4, another session's px4 and a non-px4 process of the session."""
    proc = tmp_path / 'proc'
    for pid, comm, env in ((4100, 'px4', 'HOME=/x\0SIM_SESSION=sim_session_78\0'),
                           (4200, 'px4', 'SIM_SESSION=sim_session_77\0'),
                           (4300, 'python3', 'SIM_SESSION=sim_session_78\0'),
                           (4400, 'px4', 'SIM_SESSION=sim_session_789\0')):
        d = proc / str(pid)
        d.mkdir(parents=True)
        (d / 'comm').write_text(comm + '\n')
        (d / 'environ').write_bytes(env.encode())
    y = proc / 'sys' / 'kernel' / 'yama'
    y.mkdir(parents=True)
    (y / 'ptrace_scope').write_text(scope + '\n')
    return str(proc)


class FakeRun:
    def __init__(self, answers):
        self.answers = answers      # program name -> (exit code, stdout) or an exception
        self.calls = []

    def __call__(self, cmd, capture_output, timeout):
        self.calls.append(cmd)
        a = self.answers[os.path.basename(cmd[0])]
        if isinstance(a, Exception):
            raise a
        return subprocess.CompletedProcess(cmd, a[0], stdout=a[1].encode(), stderr=b'')


def test_the_session_px4_is_found_by_its_marker(tmp_path):
    assert evidence.session_px4_pids('sim_session_78', fake_proc(tmp_path)) == [4100]
    assert evidence.session_px4_pids('sim_session_70', fake_proc(tmp_path / 'b')) == []


def test_evidence_files_are_written_and_named(tmp_path):
    run = FakeRun({'px4-work_queue': (0, 'wq:rate_ctrl ...\n'), 'px4-perf': (0, 'perf counters\n'),
                   'gdb': (0, 'Thread 1 (LWP 4100):\n#0 px4::...\n')})
    out = evidence.collect(str(tmp_path / 'res'), 'sim_session_78', run=run, proc=fake_proc(tmp_path),
                           bin_dir='/px4/bin')
    assert run.calls == [['/px4/bin/px4-work_queue', 'status'], ['/px4/bin/px4-perf'],
                         ['gdb', '-p', '4100', '-batch', '-ex', 'thread apply all bt']]
    assert {k: v['file'] for k, v in out.items()} == {
        'work_queue': 'px4_work_queue.txt', 'perf': 'px4_perf.txt', 'backtrace': 'px4_threads_bt.txt'}
    assert (tmp_path / 'res' / 'px4_work_queue.txt').read_text() == 'wq:rate_ctrl ...\n'
    assert (tmp_path / 'res' / 'px4_threads_bt.txt').read_text().startswith('Thread 1')
    assert out['backtrace']['pid'] == 4100 and 'error' not in out['backtrace']
    json.dumps(out)     # goes into result.json as it is


def test_a_refused_ptrace_is_said_not_worked_around(tmp_path):
    run = FakeRun({'px4-work_queue': (0, ''), 'px4-perf': (0, ''),
                   'gdb': (1, 'ptrace: Operation not permitted.\n')})
    out = evidence.collect(str(tmp_path / 'res'), 'sim_session_78', run=run, proc=fake_proc(tmp_path, '1'))
    assert out['backtrace']['error'] == ('ptrace not permitted as the container user '
                                         '(kernel.yama.ptrace_scope 1): no backtrace')
    assert 'Operation not permitted' in (tmp_path / 'res' / 'px4_threads_bt.txt').read_text()
    assert all(c[0] != 'sudo' for c in run.calls)


def test_commands_that_hang_or_are_missing(tmp_path):
    run = FakeRun({'px4-work_queue': subprocess.TimeoutExpired('px4-work_queue', 15.0),
                   'px4-perf': FileNotFoundError('no px4-perf'), 'gdb': (0, '')})
    out = evidence.collect(str(tmp_path / 'res'), 'sim_session_70', run=run, proc=fake_proc(tmp_path))
    assert out['work_queue']['error'] == 'timed out after 15 s'
    assert 'no px4-perf' in out['perf']['error']
    assert out['backtrace']['error'] == 'no px4 process with SIM_SESSION=sim_session_70'
    assert [c[0] for c in run.calls if c[0] == 'gdb'] == []
