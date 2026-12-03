"""Deadman keyboard control for an omni boat on the manual lane (``topics.manual``)."""

import argparse
import sys
import threading
import time
from types import SimpleNamespace

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rich.console import Console
from rich.live import Live
from rich.panel import Panel

from mhseals_hardware import com_trim
from mhseals_hardware.keyboard import KeyReader
from mhseals_hardware.configuration import load_config
from mhseals_hardware.manual_state import THRUSTERS, ManualState, ThrusterKeys, drain


def manual_panel(active='NEUTRAL', amplitude=0.25, chords=False, thruster=None, velocity=None, trim=''):
    """Render controls and the currently commanded direction."""
    if velocity == 'released':
        speed_line = ('[bold green]Released to autonomy: the keyboard sends nothing, so the auto lane drives '
                      '(no remote needed). Any drive key or Space takes over at once; G again takes it back.[/]\n')
    elif velocity is not None:
        speed_line = ('[dim]G: release to autonomy (auto lane drives; any key takes over)[/]\n' +
                      ('[bold cyan]Speed mode (drift-corrected): the speed controller holds what you ask, '
                      f'{amplitude:.0%} of top speed; V back to direct.[/] Needs drive --with controller '
                      '(the remote, if on, in GUIDED).\n' if velocity == 'on' else
                      '[bold red]Speed mode needs the speed tests applied (motion_limits.velocity).[/]\n'
                      if velocity == 'missing' else '[dim]V: speed mode (the controller corrects drift)[/]\n'))
    else:
        speed_line = ''
    mode = speed_line + (f'[bold magenta]One-thruster test: {THRUSTERS[thruster]} ({thruster + 1})[/]  W/S drive it alone '
            'forward/reverse; [bold]1-4[/] another, [bold]0[/] normal driving\n' if thruster is not None else
            '[dim]1-4: one-thruster test (FL FR RR RL)[/]\n')
    return Panel(
        '[bold]W/S or ↑/↓[/] forward/reverse    '
        '[bold]A/D[/] port/starboard\n'
        '[bold]←/→[/] rotate CCW/CW             '
        '[bold]Space[/] stop    [bold]X[/] return\n' + mode + '\n'
        f'Command: [yellow]{active}[/]    Speed: {amplitude:.0%} '
        '([bold]+/-[/] adjust by 5%)\n' +
        ('[dim]Chords: hold W+D, add ←/→. Keys stop on release; re-press a held key ~2 s after another is released.[/]'
         if chords else
         '[yellow]Single key: this terminal (or tmux) reports no releases; '
         'newest key drives.[/]') +
        '\n[dim]Space clears all motion. Input timeout clears held keys; '
        'release and press again to re-arm.[/]' + (f'\n\n{trim}' if trim else ''),
        title='Manual control', border_style='yellow')


def publish_single(publisher, index, effort):
    """One-thruster command [index, effort] (the driver drops it after 0.3 s without a repeat)."""
    from std_msgs.msg import Float32MultiArray
    publisher.publish(Float32MultiArray(data=[float(index), float(effort)]))


def publish_manual(message_publisher, command=(0.0, 0.0, 0.0)):
    """Publish one manual planar command."""
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = command
    message_publisher.publish(message)


def run_manual(message_publisher, console=None, amplitude=0.25,
               deadman_timeout=0.15, initial_timeout=0.65, status_panel=None, yaw_scale=0.5,
               single_publisher=None, velocity_publisher=None, top_speed=None, trim=None, on_trim=None,
               trim_before=None):
    """Run manual control until X, always finishing with a neutral command. With ``single_publisher``
    keys 1-4 switch to the one-thruster test: W/S's surge effort drives that thruster alone while the
    manual lane sends zero (the driver runs it only then), 0 switches back. With ``trim`` (com_trim.Trim)
    J/L/I/K/C move the CoM marker and ``on_trim(C)`` sets it on the driver at once."""
    console = console or Console()
    state = ManualState(amplitude, deadman_timeout, initial_timeout, yaw_scale)
    picked = None
    try:
        with KeyReader(report_events=True) as raw, Live(
                manual_panel(amplitude=amplitude), console=console,
                refresh_per_second=10) as live:
            keys = ThrusterKeys(raw) if single_publisher is not None or velocity_publisher is not None else raw
            modes = keys      # the mode keys' own state (G, V, 1-4); the trim layer below only wraps it
            keys = com_trim.TrimKeys(keys, trim) if trim is not None else keys
            speeding = False
            published = time.monotonic()
            while True:
                command = drain(keys, state, keys.read(timeout=0.05), time.monotonic, published)
                if command is None:
                    return
                if trim is not None and trim.dirty:
                    trim.dirty = False
                    trim.status = on_trim(trim.matrix()) if on_trim else 'dry run: not sent'
                shown = trim.lines(trim_before) if trim is not None else ''
                if getattr(modes, 'released', False):
                    if any(command):
                        modes.released = False    # a drive key takes the boat back on this very command
                    else:
                        # nothing on the manual lane: it goes stale within command_timeout and the mux
                        # hands the thrusters to the auto lane (Nav2 or a test through the controller)
                        published = time.monotonic()
                        live.update(manual_panel('RELEASED TO AUTONOMY', state.amplitude, state.chords,
                                                 None, 'released', shown))
                        continue
                thruster = getattr(keys, 'index', None) if single_publisher is not None else None
                wants_speed = bool(getattr(keys, 'velocity', False)) and velocity_publisher is not None
                if speeding and not wants_speed:
                    publish_manual(velocity_publisher)                 # leaving speed mode: ask for zero
                speeding = wants_speed and top_speed is not None
                if speeding:
                    # the keys' fraction of each axis's measured top speed, on the speed controller's input;
                    # nothing on the manual lane, so the mux hands the controller the thrusters
                    asked = (command[0] * top_speed[0], command[1] * top_speed[1],
                             command[2] / (yaw_scale or 1.0) * top_speed[2])
                    publish_manual(velocity_publisher, asked)
                    label = ' '.join(f'{axis} {value:+.2f}{unit}' for axis, value, unit in
                                     zip(('SURGE', 'SWAY', 'YAW'), asked, ('m/s', 'm/s', 'rad/s')) if value)
                    published = time.monotonic()
                    live.update(manual_panel(label or 'HOLD ZERO', state.amplitude, state.chords, None, 'on', shown))
                    continue
                if picked is not None and thruster != picked:
                    publish_single(single_publisher, picked, 0.0)     # the old one stops at once
                picked = thruster
                if thruster is not None:
                    effort = command[0]
                    publish_manual(message_publisher)
                    publish_single(single_publisher, thruster, effort)
                    label = f'{THRUSTERS[thruster]} alone {effort:+.2f}' if effort else f'{THRUSTERS[thruster]} ready'
                else:
                    label = ' '.join(f'{axis} {value:+.2f}' for axis, value in
                                     zip(('SURGE', 'SWAY', 'YAW'), command) if value)
                    publish_manual(message_publisher, command)
                published = time.monotonic()
                render = status_panel or manual_panel
                if render is manual_panel:
                    mode = None if velocity_publisher is None else (
                        'missing' if wants_speed and top_speed is None else 'off')
                    live.update(render(label or 'NEUTRAL', state.amplitude, state.chords, thruster, mode, shown))
                else:
                    live.update(render(label or 'NEUTRAL', state.amplitude, state.chords))
    finally:
        if picked is not None:
            publish_single(single_publisher, picked, 0.0)
        if velocity_publisher is not None:
            publish_manual(velocity_publisher)
        publish_manual(message_publisher)


def driver_decoupling(node, timeout=2.0):
    """(parameter client, the driver's C now) for the CoM trim; (None, None) when the driver does not answer."""
    from rclpy.parameter_client import AsyncParameterClient
    client = AsyncParameterClient(node, com_trim.DRIVER)
    if not client.wait_for_services(timeout_sec=timeout):
        return None, None
    future = client.get_parameters(['decoupling'])
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end:
        time.sleep(0.02)                  # the spin thread completes it
    values = future.result().values if future.done() and future.result() else []
    return client, (list(values[0].double_array_value) if values else None)


def send_trim(client, trim, c):
    """Set C and C- to ``c`` on the driver in one batch, without waiting (the deadman loop must not stall);
    the driver's answer lands in ``trim.status``."""
    if client is None:
        return f'{com_trim.DRIVER} did not answer at start: not set'
    from rclpy.parameter import Parameter
    future = client.set_parameters_atomically(
        [Parameter('decoupling', value=c), Parameter('decoupling_negative', value=c)])

    def answered(done):
        response = done.result()
        result = getattr(response, 'result', None)
        trim.status = ('live on the driver' if result is not None and result.successful else
                       f'REFUSED: {getattr(result, "reason", "no answer")}')
    future.add_done_callback(answered)
    return 'sending'


def report_trim(trim, before):
    """On quit: the driver keeps the trim until it restarts; a result file makes it permanent."""
    path = com_trim.save(com_trim.result(trim, before))
    print(f'CoM trim {trim.right:+d} stbd, {trim.fwd:+d} fwd: C = C- = {com_trim.fmt(trim.matrix())} '
          f'(live until drive restarts)')
    if before is not None:
        print(f'C before: {com_trim.fmt(before)}')
    print(f'keep it: astro apply {path}')


def main(args=None):
    """Run standalone keyboard control for a remote thruster node."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', help='shared hardware YAML path')
    parser.add_argument('--speed', type=float, help='initial thrust fraction, 0 to 1')
    parser.add_argument('--dry-run', action='store_true',
                        help='test terminal keys and chords without publishing ROS commands')
    argv = sys.argv if args is None else ['keyboard', *args]
    options = parser.parse_args(remove_ros_args(args=argv)[1:])
    if options.speed is not None and not 0 <= options.speed <= 1:
        parser.error('--speed must be between 0 and 1')
    config = load_config(options.config)
    if options.speed is not None:
        config['manual_amplitude'] = options.speed
    if options.dry_run:
        console = Console()
        console.print('[bold green]DRY RUN: no ROS commands or hardware outputs[/]')
        try:
            run_manual(SimpleNamespace(publish=lambda message: None), console,
                       amplitude=config['manual_amplitude'],
                       deadman_timeout=config['manual_repeat_timeout'],
                       initial_timeout=config['manual_initial_timeout'],
                       yaw_scale=config['manual_yaw_scale'], trim=com_trim.Trim())
        except (KeyboardInterrupt, EOFError):
            pass
        return
    rclpy.init(args=args)
    node = Node('keyboard_control')
    publisher = node.create_publisher(Twist, config['topics']['manual'], 10)
    # speed mode drives the manual lane through the controller, so it still outranks Nav2
    speed = node.create_publisher(Twist, config['topics']['manual_velocity'], 10)
    limits = ((config.get('characterization') or {}).get('motion_limits') or {}).get('velocity') or {}
    top = tuple(limits.get(axis) for axis in ('surge', 'sway', 'yaw'))
    top = top if all(isinstance(v, (int, float)) and v > 0 for v in top) else None
    single = None
    if config['topics'].get('single'):
        from std_msgs.msg import Float32MultiArray
        single = node.create_publisher(Float32MultiArray, config['topics']['single'], 10)
    spinning = True

    def spin():
        while spinning and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    trim = com_trim.Trim()
    client, before = driver_decoupling(node)
    try:
        run_manual(publisher, amplitude=config['manual_amplitude'],
                   deadman_timeout=config['manual_repeat_timeout'],
                   initial_timeout=config['manual_initial_timeout'],
                   yaw_scale=config['manual_yaw_scale'], single_publisher=single,
                   velocity_publisher=speed, top_speed=top,
                   trim=trim, on_trim=lambda c: send_trim(client, trim, c), trim_before=before)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        publish_manual(publisher)
        if trim.touched:
            report_trim(trim, before)
        spinning = False
        thread.join(timeout=1)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
