"""scripts/lib/session_wait.py against a small graph started here (ROS domain 71, localhost
only, no static peers). Skipped without ROS 2."""

import os
import subprocess
import sys
import time

import pytest

from conftest import HERE, REPO

pytest.importorskip('rclpy')
pytest.importorskip('lifecycle_msgs')

HELPER = os.path.join(REPO, 'scripts', 'lib', 'session_wait.py')
ENV = dict(os.environ, ROS_DOMAIN_ID='71', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_STATIC_PEERS='',
           PYTHONUNBUFFERED='1')


@pytest.fixture(scope='module')
def graph():
    p = subprocess.Popen([sys.executable, os.path.join(HERE, 'fake_graph.py')], env=ENV, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    try:
        line = p.stdout.readline()
        assert line.strip() == 'READY', line
        yield p
    finally:
        p.terminate()
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def wait(*args, timeout=20):
    t0 = time.monotonic()
    r = subprocess.run([sys.executable, HELPER, *args], env=ENV, capture_output=True, text=True, timeout=timeout + 30)
    return r.returncode, r.stdout.splitlines(), time.monotonic() - t0


def test_every_step_kind_passes(graph):
    code, lines, _ = wait('--timeout', '20', 'topic:^/fake/da[a-z]+$', 'lifecycle:fake_lifecycle=active',
                          'text:/fake/status:position=[a-z]*', 'tf:course>map', 'nodes:/fake_talker,fake_lifecycle')
    assert code == 0, lines
    oks = [ln.split()[1] for ln in lines if ln.startswith('OK ')]
    assert oks == ['topic:^/fake/da[a-z]+$', 'lifecycle:fake_lifecycle=active', 'text:/fake/status:position=[a-z]*',
                   'tf:course>map', 'nodes:/fake_talker,fake_lifecycle']
    assert 'MATCH position=confirmed' in lines
    assert all(float(ln.split()[2]) >= 0.0 for ln in lines if ln.startswith('OK '))


def test_a_missing_topic_fails_after_the_timeout_and_prints_the_graph(graph):
    code, lines, took = wait('--timeout', '3', 'topic:^/fake/data$', 'topic:^/no/such$')
    assert code == 1, lines
    assert lines[0].startswith('OK topic:^/fake/data$')
    assert 'FAIL topic:^/no/such$: no topic matches ^/no/such$' in lines
    nodes = next(ln for ln in lines if ln.startswith('NODES '))
    assert '/fake_talker' in nodes.split() and '/fake_lifecycle' in nodes.split()
    assert took >= 3.0


def test_missing_nodes_are_named(graph):
    code, lines, _ = wait('--timeout', '2', 'nodes:/fake_talker,/ghost_one,/ns/ghost_two')
    assert code == 1
    assert 'MISSING /ghost_one /ns/ghost_two' in lines


def test_wrong_lifecycle_state_says_what_it_is(graph):
    code, lines, _ = wait('--timeout', '3', 'lifecycle:/fake_lifecycle=inactive')
    assert code == 1
    assert 'FAIL lifecycle:/fake_lifecycle=inactive: /fake_lifecycle is active' in lines


def test_text_that_does_not_match(graph):
    code, lines, _ = wait('--timeout', '3', 'text:/fake/status:position=unknown')
    assert code == 1
    assert any(ln.startswith("FAIL text:/fake/status:position=unknown: last text 'position=confirmed")
               for ln in lines), lines


def test_missing_transform(graph):
    code, lines, _ = wait('--timeout', '3', 'tf:course>odom')
    assert code == 1
    fail = next(ln for ln in lines if ln.startswith('FAIL '))
    assert 'no transform course -> odom' in fail and 'map' in fail


@pytest.mark.parametrize('step', ['foo:bar', 'topic:', 'lifecycle:/x', 'text:/x', 'tf:a', 'topic:(unclosed'])
def test_wrong_steps_are_refused(step):
    code, lines, _ = wait('--timeout', '1', step)
    assert code == 2
