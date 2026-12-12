#!/usr/bin/env python3
"""Wait for parts of a simulator session with one ROS node (one DDS participant).

  session_wait.py --timeout S STEP [STEP ...]

Steps run in order under one deadline of S seconds:
  topic:REGEX              a topic whose name matches REGEX carries a message (type and QoS
                           are taken from its publishers)
  lifecycle:NODE=STATE     the lifecycle node is in STATE (service NODE/get_state)
  text:TOPIC:REGEX         a std_msgs/String topic carries text matching REGEX
  tf:PARENT>CHILD          the transform between PARENT and CHILD exists
  nodes:NAME[,NAME ...]    every named node is in the ROS graph

Output, one line each:
  OK <step> <seconds>           a step passed, after that many seconds of its own
  MATCH <text>                  what a text step matched
  FAIL <step>: <what was seen>  a step did not pass before the deadline; then
  MISSING <node> ...            (nodes steps) the nodes not in the graph, and
  NODES <node> ...              every node this helper sees in the graph
Exit code 0 when every step passed, 1 when one failed, 2 for wrong arguments.

start_sim_session.sh used a ros2 command line call per check (ros2 topic list, ros2 topic
echo, ros2 lifecycle get, tf2_echo), each a DDS participant that joins and leaves while the
stack starts. This helper does a stage's waits as one participant. It runs in the container
with the session's environment (ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE).
"""

import argparse
import re
import sys
import time

POLL_S = 0.1           # spin period
GRAPH_POLL_S = 0.25    # how often the graph is read again
SERVICE_RETRY_S = 0.5  # lifecycle: time between get_state calls


def out(line: str) -> None:
    print(line, flush=True)


def full_name(name: str) -> str:
    return '/' + name.strip('/')


class StepError(ValueError):
    pass


def parse_step(text: str):
    kind, sep, arg = text.partition(':')
    if not sep or not arg:
        raise StepError(f'{text!r}: expected KIND:ARGUMENT')
    try:
        if kind == 'topic':
            return kind, re.compile(arg)
        if kind == 'lifecycle':
            node, eq, state = arg.partition('=')
            if not eq or not node or not state:
                raise StepError(f'{text!r}: expected lifecycle:NODE=STATE')
            return kind, (full_name(node), state)
        if kind == 'text':
            topic, sep, rx = arg.partition(':')
            if not sep or not topic or not rx:
                raise StepError(f'{text!r}: expected text:TOPIC:REGEX')
            return kind, (full_name(topic), re.compile(rx))
        if kind == 'tf':
            parent, gt, child = arg.partition('>')
            if not gt or not parent or not child:
                raise StepError(f'{text!r}: expected tf:PARENT>CHILD')
            return kind, (parent, child)
        if kind == 'nodes':
            names = [full_name(n) for n in arg.split(',') if n.strip()]
            if not names:
                raise StepError(f'{text!r}: expected nodes:NAME[,NAME ...]')
            return kind, names
    except re.error as e:
        raise StepError(f'{text!r}: not a valid regular expression ({e})')
    raise StepError(f'{text!r}: unknown step kind {kind!r} (topic, lifecycle, text, tf, nodes)')


def qos_of_publishers(node, topic):
    """A subscription QoS that matches every publisher of the topic (None: no publisher):
    reliable only if all are, transient local (latched) only if all are."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    infos = node.get_publishers_info_by_topic(topic)
    if not infos:
        return None
    reliable = all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos)
    latched = all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos)
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


def graph_nodes(node):
    return sorted({(ns.rstrip('/') + '/' + name) for name, ns in node.get_node_names_and_namespaces()})


class TopicStep:
    """A message on any topic matching the pattern (raw: no deserialisation)."""

    def __init__(self, node, rx):
        self.node, self.rx = node, rx
        self.subs = {}
        self.matched = set()
        self.unknown_types = {}
        self.got = None
        self.next_graph = 0.0

    def _on_message(self, topic):
        if self.got is None:
            self.got = topic

    def poll(self, now):
        if self.got is not None:
            return True
        if now >= self.next_graph:
            self.next_graph = now + GRAPH_POLL_S
            from rosidl_runtime_py.utilities import get_message
            for topic, types in self.node.get_topic_names_and_types():
                if topic in self.subs or not self.rx.search(topic):
                    continue
                self.matched.add(topic)
                qos = qos_of_publishers(self.node, topic)
                if qos is None or not types:
                    continue
                try:
                    cls = get_message(types[0])
                except (AttributeError, ModuleNotFoundError, ValueError):
                    self.unknown_types[topic] = types[0]
                    continue
                self.subs[topic] = self.node.create_subscription(
                    cls, topic, lambda _m, t=topic: self._on_message(t), qos, raw=True)
        return self.got is not None

    def why(self):
        if not self.matched:
            return f'no topic matches {self.rx.pattern}'
        silent = sorted(self.matched)
        pubs = {t: len(self.node.get_publishers_info_by_topic(t)) for t in silent}
        why = 'no message on ' + ', '.join(f'{t} ({pubs[t]} publisher{"s" if pubs[t] != 1 else ""})'
                                           for t in silent)
        if self.unknown_types:
            why += '; type not available here: ' + ', '.join(f'{t} {k}' for t, k in self.unknown_types.items())
        return why


class TextStep:
    """A std_msgs/String message whose text matches the pattern."""

    def __init__(self, node, topic, rx):
        self.node, self.topic, self.rx = node, topic, rx
        self.sub = None
        self.last = None
        self.match = None
        self.next_graph = 0.0

    def _on_message(self, msg):
        self.last = msg.data
        m = self.rx.search(msg.data)
        if m and self.match is None:
            self.match = m.group(0)

    def poll(self, now):
        if self.match is not None:
            return True
        if self.sub is None and now >= self.next_graph:
            self.next_graph = now + GRAPH_POLL_S
            qos = qos_of_publishers(self.node, self.topic)
            if qos is not None:
                from std_msgs.msg import String
                self.sub = self.node.create_subscription(String, self.topic, self._on_message, qos)
        return self.match is not None

    def why(self):
        if self.sub is None:
            return f'no publisher of {self.topic}'
        if self.last is None:
            return f'no message on {self.topic}'
        text = self.last if len(self.last) <= 120 else self.last[:117] + '...'
        return f'last text {text!r} does not match {self.rx.pattern}'


class LifecycleStep:
    def __init__(self, node, name, state):
        from lifecycle_msgs.srv import GetState
        self.node, self.name, self.state = node, name, state
        self.cli = node.create_client(GetState, f'{name}/get_state')
        self.req = GetState.Request()
        self.future = None
        self.next_call = 0.0
        self.last = None

    def poll(self, now):
        if self.future is not None and self.future.done():
            res = self.future.result()
            self.future = None
            self.last = res.current_state.label if res is not None else None
            if self.last == self.state:
                return True
        if self.future is None and now >= self.next_call and self.cli.service_is_ready():
            self.next_call = now + SERVICE_RETRY_S
            self.future = self.cli.call_async(self.req)
        return False

    def why(self):
        if self.last is None:
            return f'no answer from {self.name}/get_state'
        return f'{self.name} is {self.last}'


class TfStep:
    _buffer = None
    _listener = None

    def __init__(self, node, parent, child):
        from tf2_ros import Buffer, TransformListener
        if TfStep._buffer is None:
            TfStep._buffer = Buffer()
            TfStep._listener = TransformListener(TfStep._buffer, node, spin_thread=False)
        self.parent, self.child = parent, child

    def poll(self, now):
        from rclpy.time import Time
        return TfStep._buffer.can_transform(self.parent, self.child, Time())

    def why(self):
        import yaml
        frames = sorted((yaml.safe_load(TfStep._buffer.all_frames_as_yaml()) or {}).keys())
        return (f'no transform {self.parent} -> {self.child} (frames seen: '
                f'{", ".join(frames[:20]) if frames else "none"})')


class NodesStep:
    def __init__(self, node, names):
        self.node, self.names = node, names
        self.missing = list(names)
        self.next_graph = 0.0

    def poll(self, now):
        if now >= self.next_graph:
            self.next_graph = now + GRAPH_POLL_S
            seen = set(graph_nodes(self.node))
            self.missing = [n for n in self.names if n not in seen]
        return not self.missing

    def why(self):
        return 'not in the graph: ' + ' '.join(self.missing)


def run(timeout_s: float, steps) -> int:
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    rclpy.init()
    node = rclpy.create_node('session_wait', start_parameter_services=False)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    deadline = time.monotonic() + timeout_s
    code = 0
    try:
        for text, (kind, arg) in steps:
            if kind == 'topic':
                step = TopicStep(node, arg)
            elif kind == 'text':
                step = TextStep(node, *arg)
            elif kind == 'lifecycle':
                step = LifecycleStep(node, *arg)
            elif kind == 'tf':
                step = TfStep(node, *arg)
            else:
                step = NodesStep(node, arg)
            t0 = time.monotonic()
            while not step.poll(time.monotonic()):
                if time.monotonic() >= deadline:
                    out(f'FAIL {text}: {step.why()}')
                    if kind == 'nodes':
                        out('MISSING ' + ' '.join(step.missing))
                    out('NODES ' + ' '.join(graph_nodes(node)))
                    return 1
                executor.spin_once(timeout_sec=POLL_S)
            if kind == 'text':
                out(f'MATCH {step.match}')
            out(f'OK {text} {time.monotonic() - t0:.1f}')
    except (KeyboardInterrupt, ExternalShutdownException):
        out('FAIL interrupted')
        code = 1
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='session_wait.py', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--timeout', type=float, required=True, help='seconds for all steps together')
    ap.add_argument('steps', nargs='+', metavar='STEP')
    a = ap.parse_args(argv)
    try:
        steps = [(s, parse_step(s)) for s in a.steps]
    except StepError as e:
        print(f'session_wait.py: {e}', file=sys.stderr)
        return 2
    return run(a.timeout, steps)


if __name__ == '__main__':
    sys.exit(main())
