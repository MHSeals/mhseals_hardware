"""ROS helpers shared by the hardware nodes."""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.signals import SignalHandlerOptions

# Longest wait before a pending SIGINT is noticed.
SPIN_SLICE_S = 0.1


def twist_from(command):
    """Build a Twist from a (surge, sway, yaw) command."""
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = (float(value) for value in command)
    return message


def twist_values(twist):
    """Return the (surge, sway, yaw) components of a Twist."""
    return (twist.linear.x, twist.linear.y, twist.angular.z)


def command_clock(node):
    """The clock command ages and ``command_timeout`` run on: the node's clock on sim time, so a sim
    running slower than real time (or paused) never times a live command stream out; otherwise
    monotonic wall time, so a stop on the boat never depends on a ROS clock. Seconds."""
    if node.get_parameter('use_sim_time').value:
        clock = node.get_clock()
        return lambda: clock.now().nanoseconds * 1e-9
    return time.monotonic


def run_node(node_factory, args=None):
    """Spin one node until shutdown; Ctrl+C exits quietly and cleanup always runs.

    Nodes that drive hardware put their fail-safe in ``destroy_node``, so it
    must run even when construction or spinning fails. rclpy's own SIGINT
    handler would shut the context down first, leaving ``destroy_node`` unable
    to publish a final neutral; with it disabled, Ctrl+C is a KeyboardInterrupt.
    Python only sees it between waits, and on sim time with a stalled /clock a
    plain spin never wakes, so spin in short wall-clock slices.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = node_factory()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=SPIN_SLICE_S)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # A shutdown racing the executor surfaces as a pybind conversion error
        # from spin; it is only benign once the context is already gone.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
