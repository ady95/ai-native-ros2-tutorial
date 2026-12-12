"""Contract tests that run the real node in a subprocess and talk to it over ROS.

The current shell's ROS_DOMAIN_ID is used as-is (never modified here), so the
tests refuse to run if foreign /battery/* entities already exist on that domain.
"""
import os
import signal
import subprocess
import sys
import time

import pytest
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters, SetParametersAtomically
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

TIMEOUT = 10.0
QUIET = 0.5

STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# The recorder must not lose a state while spin_once is busy with another message, so it
# keeps a deeper history than the publisher's depth 1 (still compatible with that QoS).
RECORDER_STATE_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def spin_until(node, predicate, timeout=TIMEOUT):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return predicate()


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def param(name, value):
    if isinstance(value, int):
        pv = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
    else:
        pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
    return Parameter(name=name, value=pv)


def call(node, client, request):
    future = client.call_async(request)
    assert spin_until(node, future.done), f'service call to {client.srv_name} timed out'
    return future.result()


class Harness:
    def __init__(self, node, proc):
        self.node = node
        self.proc = proc
        self.states = []
        self.averages = []
        self.state_sub = node.create_subscription(
            String, '/battery/state', self._on_state, RECORDER_STATE_QOS)
        self.avg_sub = node.create_subscription(
            Float32, '/battery/average', self._on_avg, 10)
        self.voltage_pub = node.create_publisher(Float32, '/battery/voltage', 10)
        self.reset_cli = node.create_client(Trigger, '/battery/reset')
        self.set_cli = node.create_client(SetParameters, '/battery_monitor/set_parameters')
        self.atomic_cli = node.create_client(
            SetParametersAtomically, '/battery_monitor/set_parameters_atomically')
        self.get_cli = node.create_client(GetParameters, '/battery_monitor/get_parameters')

    def _on_state(self, msg):
        self.states.append(msg.data)

    def _on_avg(self, msg):
        self.averages.append(msg.data)

    def wait_ready(self):
        for cli in (self.reset_cli, self.set_cli, self.atomic_cli, self.get_cli):
            assert cli.wait_for_service(timeout_sec=TIMEOUT), f'{cli.srv_name} not available'
        assert spin_until(
            self.node, lambda: self.voltage_pub.get_subscription_count() >= 1
        ), 'node never subscribed to /battery/voltage'
        # Endpoint counts can include stale entities of the previous test's node, and samples
        # sent before the real match exists are lost (/battery/average is volatile, and
        # /battery/state replays only its last value). So prove the round trip end to end.
        deadline = time.monotonic() + TIMEOUT
        while not (self.averages and self.states) and time.monotonic() < deadline:
            self.voltage_pub.publish(Float32(data=12.0))
            spin_for(self.node, 0.1)
        assert self.averages and self.states, 'probe sample never made the round trip'
        spin_for(self.node, QUIET)  # drain in-flight probe samples before clearing node state
        assert self.reset().success is True
        self.averages.clear()
        self.states.clear()

    def publish(self, value):
        """Publish one sample and wait until its average arrives."""
        before = len(self.averages)
        self.voltage_pub.publish(Float32(data=float(value)))
        assert spin_until(self.node, lambda: len(self.averages) > before), 'no average received'
        return self.averages[-1]

    def settle(self):
        spin_for(self.node, QUIET)

    def reset(self):
        return call(self.node, self.reset_cli, Trigger.Request())

    def set_params(self, **values):
        req = SetParameters.Request(parameters=[param(k, v) for k, v in values.items()])
        return call(self.node, self.set_cli, req).results

    def set_atomic(self, **values):
        req = SetParametersAtomically.Request(parameters=[param(k, v) for k, v in values.items()])
        return call(self.node, self.atomic_cli, req).result

    def get_param(self, name):
        res = call(self.node, self.get_cli, GetParameters.Request(names=[name]))
        v = res.values[0]
        return v.integer_value if v.type == ParameterType.PARAMETER_INTEGER else v.double_value


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    probe = rclpy.create_node('battery_contract_probe')
    spin_for(probe, 1.0)
    names = [n for n, _ in probe.get_node_names_and_namespaces()]
    topics = [t for t, _ in probe.get_topic_names_and_types() if t.startswith('/battery')]
    probe.destroy_node()
    if 'battery_monitor' in names or topics:
        rclpy.shutdown()
        pytest.fail(
            f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")} already has battery entities '
            f'(nodes={names}, topics={topics}); another experiment is using this domain')
    yield
    rclpy.shutdown()


@pytest.fixture
def harness(ros_context):
    proc = subprocess.Popen(
        [sys.executable, '-m', 'battery_monitor.battery_monitor_node'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    node = rclpy.create_node('battery_contract_test')
    h = Harness(node, proc)
    try:
        h.wait_ready()
        yield h
    finally:
        node.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=TIMEOUT)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        proc.stdout.close()
        proc.stderr.close()


def test_state_published_only_on_change(harness):
    harness.set_params(window=1)
    for v in (12.0, 12.0, 12.0):
        harness.publish(v)
    harness.settle()
    assert harness.states == ['OK']

    harness.publish(10.8)
    harness.publish(10.9)
    harness.settle()
    assert harness.states == ['OK', 'LOW']

    harness.publish(10.0)
    harness.publish(10.1)
    harness.settle()
    assert harness.states == ['OK', 'LOW', 'CRITICAL']

    # hysteresis: 10.6 < 10.5 + 0.2 keeps CRITICAL (no new message)
    harness.publish(10.6)
    harness.settle()
    assert harness.states == ['OK', 'LOW', 'CRITICAL']

    harness.publish(10.75)
    harness.settle()
    assert harness.states == ['OK', 'LOW', 'CRITICAL', 'LOW']


def test_average_uses_window(harness):
    assert harness.publish(10.0) == pytest.approx(10.0)
    assert harness.publish(12.0) == pytest.approx(11.0)
    assert harness.publish(14.0) == pytest.approx(12.0)


def test_reset_clears_samples_and_state(harness):
    for v in (12.0, 12.0, 12.0):
        harness.publish(v)
    harness.settle()
    assert harness.states == ['OK']

    response = harness.reset()
    assert response.success is True

    assert harness.publish(9.5) == pytest.approx(9.5)
    harness.settle()
    # state was cleared, so the first judgement after reset is published again
    assert harness.states == ['OK', 'CRITICAL']


def test_late_subscriber_gets_last_state(harness):
    harness.set_params(window=1)
    harness.publish(12.0)
    harness.publish(10.8)
    harness.settle()
    assert harness.states == ['OK', 'LOW']

    late = []
    harness.node.create_subscription(
        String, '/battery/state', lambda m: late.append(m.data), STATE_QOS)
    assert spin_until(harness.node, lambda: late), 'late subscriber got no state'
    harness.settle()
    assert late == ['LOW']


def test_invalid_parameter_changes_are_rejected(harness):
    bad = harness.set_params(critical_threshold=11.5)
    assert bad[0].successful is False
    bad = harness.set_params(critical_threshold=11.0)
    assert bad[0].successful is False
    bad = harness.set_params(low_threshold=10.0)
    assert bad[0].successful is False
    bad = harness.set_params(window=0)
    assert bad[0].successful is False
    bad = harness.set_params(window=-3)
    assert bad[0].successful is False

    assert harness.get_param('critical_threshold') == pytest.approx(10.5)
    assert harness.get_param('low_threshold') == pytest.approx(11.0)
    assert harness.get_param('window') == 5

    ok = harness.set_params(low_threshold=12.0, critical_threshold=11.5)
    assert all(r.successful for r in ok)
    assert harness.get_param('low_threshold') == pytest.approx(12.0)


def test_rejected_change_has_no_side_effects(harness):
    for v in (1.0, 2.0, 3.0, 4.0, 5.0):
        harness.publish(v)

    # window=2 would shrink the buffer, but the same request is invalid overall
    result = harness.set_atomic(window=2, critical_threshold=11.5)
    assert result.successful is False
    assert harness.get_param('window') == 5
    # buffer untouched: 2,3,4,5,6 -> 4.0 (a shrunk buffer would give 5.5)
    assert harness.publish(6.0) == pytest.approx(4.0)


def test_window_change_resizes_buffer_after_acceptance(harness):
    for v in (10.0, 11.0, 12.0):
        harness.publish(v)
    results = harness.set_params(window=2)
    assert results[0].successful is True
    assert harness.get_param('window') == 2
    # kept the most recent sample (12.0), then 13.0 arrives
    assert harness.publish(13.0) == pytest.approx(12.5)


def test_sigint_shuts_down_cleanly(harness):
    harness.publish(12.0)
    harness.proc.send_signal(signal.SIGINT)
    assert harness.proc.wait(timeout=TIMEOUT) == 0
    assert 'Traceback' not in harness.proc.stderr.read()
