"""Mix ROS effort commands into the thruster pins: the config's ``group`` of the robot's pin map.

Input: ``topics.applied`` (Twist effort, the command_mux output) goes through the decoupling,
mixer and reversals (thruster_mixer, docs/CONTROL.md) to four efforts, which the group's ESC pins
(FL, FR, RR, RL; tether) turn into pulses. Without a message for ``command_timeout`` they go
neutral. Which board and pin each thruster is, and whether it is real or a simulator's virtual
board, is the pin map's (astro tether).

Output: the pins; their pulses on ``pwm_topic`` (UInt16MultiArray, FL, FR, RR, RL, us, read back
from the pins) at 20 Hz and after each command, and on /pins/state with every other pin owner, so
a bag and a simulator always see the actuation.

Safety: with ``estop_cuts_power`` the RC stop-channel edge on ``topics.rc`` cuts the group's power
pin and latches (estop.py). The ``~/estop`` service (std_srvs/Trigger) is the operator's e-stop: the
same latched cut. ``~/clear`` (std_srvs/Trigger, ``astro estop clear``) powers the ESCs again at
neutral; it refuses while the stop switch is still down. Losing RC never cuts: the mux falls through and the command timeout brings neutral. SIGTERM shuts down like Ctrl+C. The power pin's ``heartbeat`` toggles it for a
heartbeat circuit. ``~/status`` (latched String JSON) reports the power, the e-stop and the
live correction.

Config: read once at start (``config_file``, ``-p`` overrides win). Only the correction C
(``decoupling``, ``decoupling_negative``) changes live through ``ros2 param set``, validated as
a batch; a ``decoupling`` set alone moves ``decoupling_negative`` with it while the two are equal.
"""

import json
import math
import signal
import time
import uuid

from geometry_msgs.msg import Twist
from mavros_msgs.msg import RCIn
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from std_msgs.msg import Float32MultiArray, String, UInt16MultiArray
from std_srvs.srv import Trigger

from tether import ros as pins_ros

from mhseals_hardware.configuration import (
    BrokenState, config_sha, declared, load_layers, plain, validate_config,
)
from mhseals_hardware.estop import RemoteEstop
from mhseals_hardware.outputs import open_thrusters, power_on, power_state
from mhseals_hardware.ros_util import command_clock, run_node, twist_values
from mhseals_hardware.thruster_mixer import (
    single_allowed, single_efforts, thruster_efforts, validate_decoupling, validate_mixer,
    validate_reverse_ratio, validate_reversed,
)

READBACK_HZ = 20.0  # pwm_topic rate (also published after each command); a simulator treats silence as loss
HEARTBEAT_STALL = 0.15  # s between flips; under the heartbeat circuit's ~0.22 s timeout
# Under 10 Hz a flip is more than HEARTBEAT_STALL away; over 100 Hz the circuit cannot follow.
HEARTBEAT_RANGE = (10.0, 100.0)
# The only settings that change in a running driver, through SetParameters.
PARAMETER_KEYS = ('decoupling', 'decoupling_negative')
STATUS_QOS = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class ThrusterPWMNode(Node):
    """Fail-neutral bridge from the mux effort to the configured thruster outputs."""

    def __init__(self):
        super().__init__('thruster_pwm_node')
        # Every flat hardware setting is a ROS parameter defaulting to the loaded config; the
        # mappings (command_mux, controller, characterization) come from the YAML only.
        self.declare_parameter('config_file', '')
        config_file = self.get_parameter('config_file').value or None
        loaded, _, self.profile = load_layers(config_file)
        self.config = validate_config(declared(self, loaded))
        self.declared = {key for key, value in self.config.items() if not isinstance(value, dict)}
        self.session = uuid.uuid4().hex[:8]
        self.status_pub = self.create_publisher(String, '~/status', STATUS_QOS)
        self.apply(self.config)
        # Opening arms the ESCs at neutral, then powers them; destroy_node disarms them.
        self.pins, self.thrusters = open_thrusters(self.config)
        try:
            self._start()
        except BaseException:
            self.pins.close()  # run_node never gets a node to destroy
            raise

    def _start(self):
        """Everything after the pins open; a failure here closes them again."""
        self.estop = RemoteEstop(self.thrusters, self.config, self.config['estop_cuts_power'])
        self.last_beat = None
        topics = self.config['topics']
        power = self.thrusters.power
        beat = power.params['heartbeat'] if power is not None else 0
        if beat:
            if not HEARTBEAT_RANGE[0] <= beat <= HEARTBEAT_RANGE[1]:
                raise ValueError(f'power pin {power.name} heartbeat {beat:g} Hz: 0 (steady) or '
                                 f'{HEARTBEAT_RANGE[0]:g}-{HEARTBEAT_RANGE[1]:g} (the stall check is '
                                 f'{HEARTBEAT_STALL} s)')
            # Two flips per cycle; a stopped, killed or hung node stops the heartbeat.
            self.create_timer(0.5 / beat, self.heartbeat)
        # Operator e-stop: the same latched cut, cause 'operator'.
        self.create_service(Trigger, '~/estop', self.estop_service)
        self.create_service(Trigger, '~/clear', self.clear_service)
        self.now = command_clock(self)    # command ages; the e-stop and heartbeat stay on wall time
        self.last_command_time = self.now()
        self.timed_out = False
        self.publish_status()
        if self.estop.enabled:
            self.create_subscription(RCIn, topics['rc'], self.rc_callback,
                                     qos_profile_sensor_data)
        self.create_subscription(Twist, topics['applied'], self.cmd_vel_callback, 10)
        # The one-thruster test (a teleop's per-thruster keys): [index, effort] on topics.single, used only while
        # the mux applies zero from the manual lane or none (single_allowed); its own age limits it.
        self.single, self.single_time, self.mux_state = None, None, None
        if topics.get('single'):
            self.create_subscription(Float32MultiArray, topics['single'], self.single_callback, 10)
            self.create_subscription(String, topics['mux_state'], self.mux_callback, STATUS_QOS)
        self.readback_pub = self.create_publisher(UInt16MultiArray, self.config['pwm_topic'], 10)
        self.create_timer(1.0 / READBACK_HZ, self.publish_readback)
        self.pin_state = pins_ros.attach(self, self.pins)
        self.add_pre_set_parameters_callback(self.follow_correction)
        self.add_on_set_parameters_callback(self.check_parameters)
        self.add_post_set_parameters_callback(self.commit_parameters)
        self.create_timer(0.1, self.watchdog_callback)
        pin_map = self.pins.map
        self.get_logger().info(
            f"thruster control ready (group {self.thrusters.name}: "
            + ', '.join(f'{m.name} {m.spec.at}' for m in self.thrusters.members)
            + (f', power {power.name} {power.spec.at}' if power is not None else ', no power pin')
            + f"; {pin_map.file})")

    def apply(self, config):
        if isinstance(config['command_timeout'], bool):
            raise ValueError('command_timeout must be numeric, not bool')
        self.command_timeout = float(config['command_timeout'])
        self.mixer = validate_mixer(config['thruster_matrix'])
        self.decoupling = validate_decoupling(config['decoupling'])
        self.decoupling_negative = validate_decoupling(config['decoupling_negative'])
        self.reversed = validate_reversed(config['reversed'])
        self.reverse_ratio = validate_reverse_ratio(config['reverse_thrust_ratio'])

    def follow_correction(self, parameters):
        """A C set alone carries C- along while C- follows it, as an unset YAML C- does."""
        names = {parameter.name for parameter in parameters}
        if ('decoupling' not in names or 'decoupling_negative' in names
                or list(self.config['decoupling_negative']) != list(self.config['decoupling'])):
            return parameters
        source = next(parameter for parameter in parameters if parameter.name == 'decoupling')
        return list(parameters) + [Parameter('decoupling_negative', source.type_, source.value)]

    def check_parameters(self, parameters):
        """Live keys are validated as a batch; every other setting applies at the next start."""
        changes = {}
        for parameter in parameters:
            if parameter.name in PARAMETER_KEYS:
                changes[parameter.name] = plain(parameter.value)
            elif parameter.name in self.declared | {'config_file'}:
                return SetParametersResult(
                    successful=False, reason='applies at the next start; edit hardware.yaml')
        try:
            self.live_config(changes)
        except (ValueError, TypeError, KeyError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def commit_parameters(self, parameters):
        """Runs once the batch is stored: the driver uses what GetParameters now reads."""
        changes = {parameter.name: plain(parameter.value) for parameter in parameters
                   if parameter.name in PARAMETER_KEYS}
        if not changes:
            return
        self.config = self.live_config(changes)
        self.apply(self.config)
        self.get_logger().info('parameters applied live: ' + ', '.join(
            f'{key}={value}' for key, value in changes.items()))
        self.publish_status()

    def live_config(self, changes):
        """The running config with ``changes``, fully validated; raises on a bad one."""
        return validate_config(dict(self.config, **changes))

    def publish_status(self):
        """Latched ~/status: what the driver runs (power, e-stop, config hash, pins, live C)."""
        group = self.thrusters
        self.status_pub.publish(String(data=json.dumps({
            'session': self.session, 'power': power_state(group), 'estop': self.estop.state(),
            'config_sha': config_sha(self.config),  # the snapshot, -p and live sets included
            'pins': {'group': group.name, 'file': str(self.pins.map.file),
                     **{m.name: m.spec.at for m in group.members},
                     **({group.power.name: group.power.spec.at} if group.power is not None else {})},
            'live': {key: list(self.config[key]) if isinstance(self.config[key], (list, tuple))
                     else self.config[key] for key in PARAMETER_KEYS}})))

    def cmd_vel_callback(self, message):
        # Twist effort -> per-thruster effort -> the ESC pins (each makes its own pulse).
        values = twist_values(message)
        if not all(math.isfinite(value) for value in values):
            # A NaN or inf must not crash the node (and with it RC): go neutral.
            self.thrusters.safe()
            self.get_logger().warning('non-finite cmd_vel; thrusters neutral',
                                      throttle_duration_sec=1.0)
            return
        age = None if self.single_time is None else self.now() - self.single_time
        if self.single is not None and single_allowed(values, self.mux_state, age):
            self.drive(single_efforts(self.single[0], self.single[1], self.reversed))
            return
        self.drive(thruster_efforts(values, self.mixer, self.reversed, self.decoupling,
                                    self.decoupling_negative, self.reverse_ratio))

    def single_callback(self, message):
        """[index, effort]: run one thruster alone (checked again on every applied command)."""
        data = list(message.data)
        if len(data) == 2 and all(math.isfinite(v) for v in data) and 0 <= data[0] < 4:
            self.single, self.single_time = (int(data[0]), float(data[1])), self.now()
        else:
            self.single = None

    def mux_callback(self, message):
        try:
            state = json.loads(message.data)
        except ValueError:
            state = None
        self.mux_state = state if isinstance(state, dict) else None

    def rc_callback(self, message):
        """Remote e-stop: the stop-channel edge cuts the power pin and latches until ~/clear."""
        self.estop_step(self.estop.rc, message.channels)

    def estop_step(self, step, *args):
        """One e-stop update (a frame, or the stream aging); report a cut."""
        try:
            cut = step(*args, time.monotonic(), time.time_ns())
        except Exception as error:  # a failed cut is latched; report, keep the node (and RC) alive
            self.get_logger().error(f'remote e-stop cut failed: {error}')
            cut = self.estop.latched
        if cut:
            self.get_logger().error(f'remote e-stop ({self.estop.cause}): ESC power cut and '
                                    'latched; astro estop clear restores it')
            self.publish_status()

    def estop_service(self, _request, response):
        """Cut and latch now; success means ESC power is off (an earlier cut keeps its cause)."""
        self.estop_step(self.estop.trip, 'operator')
        response.success = self.estop.latched and not power_on(self.thrusters)
        response.message = (f'latched ({self.estop.cause})' if response.success else
                            'cut failed: ESC power may still be on')
        return response

    def clear_service(self, _request, response):
        """Clear the latch (astro estop clear); refused while the stop switch is down."""
        try:
            response.success, response.message = self.estop.clear()
        except Exception as error:
            response.success, response.message = False, f'clear failed: {error}'
        if response.success:
            self.last_beat = None    # a fresh heartbeat, not a stall since the cut
            self.get_logger().warning(f'e-stop {response.message}')
            self.publish_status()
        return response

    def heartbeat(self):
        """Flip the enable; a gap long enough for the circuit to drop latches a cut,
        so power never comes back by itself when a stalled node resumes. Latched, it
        never flips, even when the cut's write failed and the line still reads on."""
        if self.estop.latched:
            return
        now = time.monotonic()
        if self.last_beat is not None and now - self.last_beat > HEARTBEAT_STALL:
            self.estop_step(self.estop.trip, 'stall')
        self.last_beat = now
        self.thrusters.power.beat()

    def drive(self, efforts):
        if self.estop.latched:
            return  # cut and neutral until ~/clear
        self.thrusters.effort(efforts)
        self.last_command_time = self.now()
        self.timed_out = False
        self.publish_readback()
        self.pin_state.publish()

    def publish_readback(self):
        """pwm_topic: the pulses the pins hold now, read back from them (FL, FR, RR, RL)."""
        try:
            pulses = [int(pulse) for pulse in self.thrusters.read()]
        except Exception as failure:  # an unreadable pin must not stop the driver
            self.get_logger().warning(f'pwm readback failed: {failure}', throttle_duration_sec=5.0)
            return
        self.readback_pub.publish(UInt16MultiArray(data=pulses))

    def watchdog_callback(self):
        self.retry_cut()
        # Fail neutral when the command stream stops (crashed teleop, lost link).
        if (not self.timed_out and self.now() - self.last_command_time >
                self.command_timeout):
            self.thrusters.safe()
            self.timed_out = True
            self.get_logger().warning('commands timed out; thrusters neutral')

    def retry_cut(self):
        """Latched but the power write failed, so the pin still powers the ESCs: retry."""
        if not (self.estop.latched and power_on(self.thrusters)):
            return
        try:
            self.thrusters.power.write(False)
        except Exception as error:
            self.get_logger().error(f'e-stop cut retry failed: {error}',
                                    throttle_duration_sec=1.0)
            return
        self.get_logger().error('e-stop cut retry succeeded: ESC power off')
        self.publish_status()

    def destroy_node(self):
        # A second Ctrl+C or a SIGTERM must not cut the power-off and neutral writes short.
        previous = {}
        for signum in (signal.SIGINT, signal.SIGTERM):
            try:
                previous[signum] = signal.signal(signum, signal.SIG_IGN)
            except ValueError:  # not the main thread: nothing to ignore there
                pass
        try:
            self.pins.close()
        finally:
            try:
                super().destroy_node()
            finally:
                for signum, handler in previous.items():
                    signal.signal(signum, handler)


def stop_on_sigterm(_signum, _frame):
    """SIGTERM runs the same shutdown as Ctrl+C (destroy_node: power off, neutral).

    A repeat is ignored so it cannot interrupt that cleanup; SIGKILL still can.
    """
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    signal.signal(signal.SIGTERM, stop_on_sigterm)
    try:
        run_node(ThrusterPWMNode, args)
    except BrokenState as error:  # never the defaults' calibration in its place: one line, not a traceback
        raise SystemExit(f'thruster_pwm_node refused to start: {error}')


if __name__ == '__main__':
    main()
