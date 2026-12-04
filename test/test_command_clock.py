"""Command ages run on sim time on a sim (a slow or paused sim never times a live stream out) and on monotonic
wall time otherwise. Needs rclpy (the dev container); skipped without it."""

import time

import pytest

rclpy = pytest.importorskip('rclpy')

from builtin_interfaces.msg import Time  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402

from mhseals_hardware.ros_util import command_clock  # noqa: E402


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_sim_time_follows_clock_and_stands_still_when_it_does(ros):
    node = rclpy.create_node('aged', parameter_overrides=[Parameter('use_sim_time', value=True)])
    probe = rclpy.create_node('clock')
    clock = probe.create_publisher(Clock, '/clock', 10)
    now = command_clock(node)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    def tick(seconds):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and now() != seconds:
            clock.publish(Clock(clock=Time(sec=seconds)))
            executor.spin_once(timeout_sec=0.02)
        return now()
    assert tick(5) == 5.0
    time.sleep(0.3)                     # wall time passes, the sim's doesn't
    assert now() == 5.0
    assert tick(6) == 6.0
    node.destroy_node()
    probe.destroy_node()


def test_without_sim_time_it_is_monotonic_wall_time(ros):
    node = rclpy.create_node('aged')
    assert command_clock(node) is time.monotonic
    node.destroy_node()
