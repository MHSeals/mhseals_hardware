"""A simulator's thruster pulses from its virtual board, while the thruster driver is not running.

On a sim robot the thrusters are pins on tether's virtual board, and the simulator moves the boat from
``pwm_topic`` (FL, FR, RR, RL, us). thruster_pwm_node publishes that topic while it runs. With it stopped,
whatever holds the pins (``astro tether test thrusters 1600``) still writes them, as it would on the boat, and
this relay publishes what the board holds, so the sim boat moves as the real one would. It publishes nothing
while thruster_pwm_node runs, and never claims or writes a pin.

The sim's sensors layer starts it (mhseals_nav sensors.launch.py). On a pin map without a virtual board it
logs that and exits.
"""

from rclpy.node import Node
from std_msgs.msg import UInt16MultiArray

from mhseals_hardware.configuration import load_config
from mhseals_hardware.outputs import thruster_group
from mhseals_hardware.ros_util import run_node

RATE_HZ = 20.0           # as thruster_pwm_node's readback: a simulator treats silence as loss
DRIVER = 'thruster_pwm_node'


def pulses(pin_map, group, peek):
    """[us] for the group's pins (FL, FR, RR, RL) as the virtual board holds them, else None (never written)."""
    found = []
    for name in group.pins:
        spec = pin_map.pins[name]
        record = peek(f'{spec.board.name}/{spec.pin}')
        if record is None or record.get('value') is None:
            return None
        found.append(int(round(spec.kind.value(record['value'], spec.params))))
    return found


def virtual_group(config, pin_map=None):
    """(pin map, group) when every thruster is on a virtual board, else None."""
    pin_map, group = thruster_group(config, pin_map)
    if all(pin_map.pins[name].board.driver == 'virtual' for name in group.pins):
        return pin_map, group
    return None


class SimPinsRelay(Node):
    def __init__(self):
        super().__init__('sim_pins_relay')
        from tether.drivers import virtual
        self.peek = virtual.peek
        config = load_config()
        found = virtual_group(config)
        self.pin_map, self.group = found or (None, None)
        if found is None:
            self.get_logger().info('the thrusters are not on a virtual board: nothing to relay')
            return
        self.publisher = self.create_publisher(UInt16MultiArray, config['pwm_topic'], 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def tick(self):
        if DRIVER in self.get_node_names():
            return
        found = pulses(self.pin_map, self.group, self.peek)
        if found is not None:
            self.publisher.publish(UInt16MultiArray(data=found))


def main(args=None):
    run_node(SimPinsRelay, args)
