"""thruster_pwm_node end to end on a virtual pin map: a command reaches the pins, /thrusters/pwm and /pins/state
(FL, FR, RR, RL); the operator e-stop cuts the power pin and holds neutral; clear powers it again; the command
timeout goes neutral. Needs rclpy and mavros_msgs (the dev container); skipped without them."""

import json
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('mavros_msgs')

from geometry_msgs.msg import Twist  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String, UInt16MultiArray  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from tether.drivers import virtual  # noqa: E402

MAP = """boards: {main: {type: virtual}}
pins:
  thruster_fl:    {at: main/a, kind: esc}
  thruster_fr:    {at: main/b, kind: esc}
  thruster_rr:    {at: main/c, kind: esc}
  thruster_rl:    {at: main/d, kind: esc}
  thruster_power: {at: main/p, kind: switch}
groups:
  thrusters: {pins: [thruster_fl, thruster_fr, thruster_rr, thruster_rl], power: thruster_power}
"""


@pytest.fixture
def node(tmp_path, monkeypatch):
    monkeypatch.setenv('TETHER_LOCKS', str(tmp_path / 'locks'))
    (tmp_path / 'pins.yaml').write_text(MAP)
    monkeypatch.setenv('TETHER_MAP', str(tmp_path / 'pins.yaml'))
    (tmp_path / 'hardware.yaml').write_text('{}\n')
    monkeypatch.setenv('MHSEALS_HARDWARE_CONFIG', str(tmp_path / 'hardware.yaml'))
    virtual.LINES.clear()
    rclpy.init()
    from mhseals_hardware.thruster_pwm_node import ThrusterPWMNode
    driver = ThrusterPWMNode()
    yield driver
    driver.destroy_node()
    assert virtual.LINES == {}          # every pin released
    rclpy.try_shutdown()


def spin(nodes, done, seconds=3.0):
    executor = rclpy.executors.SingleThreadedExecutor()
    for n in nodes:
        executor.add_node(n)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and not done():
        executor.spin_once(timeout_sec=0.02)
    for n in nodes:
        executor.remove_node(n)
    return done()


def call(nodes, client):
    future = client.call_async(Trigger.Request())
    assert spin(nodes, future.done)
    return future.result()


def test_command_estop_clear_and_timeout(node):
    from mhseals_hardware.thruster_mixer import mix_stages
    from mhseals_hardware.thruster_pwm_node import STATUS_QOS
    probe = rclpy.create_node('probe')
    pwm, state, status = [], [], []
    probe.create_subscription(UInt16MultiArray, '/thrusters/pwm', lambda m: pwm.append(list(m.data)), 10)
    probe.create_subscription(JointState, '/pins/state', state.append, 10)
    probe.create_subscription(String, '/thruster_pwm_node/status', lambda m: status.append(json.loads(m.data)),
                              STATUS_QOS)
    cmd = probe.create_publisher(Twist, node.config['topics']['applied'], 10)
    both = [node, probe]
    assert spin(both, lambda: cmd.get_subscription_count() and status)
    assert status[-1]['power'] == 'on' and status[-1]['pins']['thruster_fl'] == 'main/a'
    assert virtual.LINES['main/p'].value is True

    twist = Twist()
    twist.linear.x = 0.4
    expected = mix_stages((0.4, 0.0, 0.0), node.mixer)['pulses']      # FL, FR, RR, RL at the default ESC range
    cmd.publish(twist)
    assert spin(both, lambda: pwm and pwm[-1] == expected)
    assert spin(both, lambda: state and dict(zip(state[-1].name, state[-1].position)).get('thruster_fl')
                == expected[0])
    assert virtual.LINES['main/a'].value == (20_000_000, expected[0] * 1000)

    estop = probe.create_client(Trigger, '/thruster_pwm_node/estop')
    assert call(both, estop).success
    assert virtual.LINES['main/p'].value is False
    assert all(virtual.LINES[f'main/{p}'].value == (20_000_000, 1_500_000) for p in 'abcd')
    cmd.publish(twist)                                                # latched: commands are ignored
    spin(both, lambda: False, 0.2)
    assert virtual.LINES['main/a'].value == (20_000_000, 1_500_000)

    clear = probe.create_client(Trigger, '/thruster_pwm_node/clear')
    assert call(both, clear).success and virtual.LINES['main/p'].value is True
    cmd.publish(twist)
    assert spin(both, lambda: virtual.LINES['main/a'].value == (20_000_000, expected[0] * 1000))
    # No command for command_timeout: neutral.
    assert spin(both, lambda: virtual.LINES['main/a'].value == (20_000_000, 1_500_000),
                node.command_timeout + 1.0)
    probe.destroy_node()
