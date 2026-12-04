"""calibrated_velocity_controller's two lanes end to end: Nav2's velocity drives the auto lane only while the
mux says auto; a person's velocity on topics.manual_velocity drives the manual lane, and yields only to rc or
hold. Needs rclpy (the dev container); skipped without it."""

import json
import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import String  # noqa: E402

HARDWARE = """characterization:
  velocity_gain:
    surge: {surge: 0.6, sway: 0.0, yaw: 0.0}
    sway: {surge: 0.0, sway: 0.4, yaw: 0.0}
    yaw: {surge: 0.05, sway: 0.0, yaw: 0.3}
  motion_limits:
    velocity: {surge: 0.6, sway: 0.4, yaw: 0.3}
controller: {drift_limit: 0.3, feedback: false}
"""


@pytest.fixture
def lanes(tmp_path, monkeypatch):
    (tmp_path / 'hardware.yaml').write_text(HARDWARE)
    monkeypatch.setenv('MHSEALS_HARDWARE_CONFIG', str(tmp_path / 'hardware.yaml'))
    # a domain of its own: a drive stack running on this machine must not answer the probe
    monkeypatch.setenv('ROS_DOMAIN_ID', str(150 + os.getpid() % 80))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    from mhseals_hardware.configuration import load_config
    from mhseals_hardware.velocity_controller import STATE_QOS, VelocityController
    node = VelocityController()
    probe = rclpy.create_node('probe')
    topics = load_config()['topics']
    got = {'effort': [], 'manual': []}
    for lane in got:
        probe.create_subscription(Twist, topics[lane], lambda m, lane=lane: got[lane].append(m.linear.x), 10)
    pubs = {k: probe.create_publisher(Twist, topics[k], 10) for k in ('auto', 'manual_velocity')}
    state = probe.create_publisher(String, topics['mux_state'], STATE_QOS)
    odom = probe.create_publisher(Odometry, topics['odom'], 10)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    def spin(seconds=0.3):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

    def mux(lane):
        state.publish(String(data=json.dumps({'schema': 'mhseals.mux/1', 'input': lane})))
        spin()

    def send(topic, surge):
        at_rest = Odometry()
        at_rest.header.frame_id = 'odom'
        at_rest.pose.pose.orientation.w = 1.0
        odom.publish(at_rest)                     # fresh odometry, or the law gives zero
        spin(0.1)
        got['effort'].clear()
        got['manual'].clear()
        message = Twist()
        message.linear.x = surge
        pubs[topic].publish(message)
        spin()
        return got

    while not all(p.get_subscription_count() for p in (*pubs.values(), odom)):
        spin(0.05)
    yield mux, send
    node.destroy_node()
    probe.destroy_node()
    rclpy.try_shutdown()


def test_a_persons_velocity_drives_the_manual_lane_and_yields_only_to_rc_or_hold(lanes):
    mux, send = lanes
    mux('idle')
    assert send('manual_velocity', 0.3)['manual'] == [pytest.approx(0.5)]      # 0.3 m/s / gain 0.6, feed-forward
    assert send('auto', 0.3) == {'effort': [0.0], 'manual': []}                 # not auto: Nav2 sends neutral
    mux('auto')
    assert send('auto', 0.3)['effort'] == [pytest.approx(0.5)]
    assert send('manual_velocity', 0.3)['manual'] == [pytest.approx(0.5)]      # the keys still drive under auto
    for held in ('hold', 'rc'):
        mux(held)
        assert send('manual_velocity', 0.3)['manual'] == [0.0]
