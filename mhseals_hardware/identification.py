"""Find which thruster each pin of the thruster group drives by pulsing them one at a time.

The operator watches the boat (tied up, propellers clear and submerged) and answers which thruster moved,
which way its propeller turned, and whether its thrust pointed the expected way. No sensors are involved.
The wiring is then fixed in the pin map: the pin named for each position moves to where the pin that drove
that position is (the vessel's pins.yaml), and ``reversed`` saves to the hardware config.
"""

import argparse
import copy
import time

from rich.console import Console
from rich.panel import Panel

from mhseals_hardware.configuration import configure_args, update_config
from mhseals_hardware.keyboard import KeyReader
from mhseals_hardware.menu import Cancelled, select_option  # noqa: F401 (Cancelled re-exported)
from mhseals_hardware.outputs import open_thrusters, thruster_group
from mhseals_hardware.thruster_mixer import POSITIONS, channel_map_from_observations

# A gentle pulse is enough to see which thruster moves.
IDENTIFY_EFFORT = 0.15
PULSE_SECONDS = 0.75
SETTLE_SECONDS = 0.5
# ESCs need uninterrupted neutral after power-up before they accept throttle.
ARMING_SECONDS = 5.0
ABORT_KEYS = ('space', 'q', 'escape')
POSITION_NAMES = {'fl': 'front-left', 'fr': 'front-right', 'rr': 'rear-right', 'rl': 'rear-left'}


def hold(group, efforts, seconds, keys, clock=time.monotonic):
    """Keep writing ``efforts`` to the group for ``seconds``; Space/Q/Esc stops at neutral and raises."""
    deadline = clock() + seconds
    while True:
        group.effort(efforts)
        remaining = deadline - clock()
        if remaining <= 0:
            return
        key = keys.read(timeout=min(0.05, remaining))
        if key and key.lower() in ABORT_KEYS:
            group.safe()
            raise Cancelled('identification cancelled; thrusters neutral')


def identify_thrusters(group, prompt, choose, emit=lambda *args, **kwargs: None,
                       open_keys=KeyReader, clock=time.monotonic, effort=IDENTIFY_EFFORT):
    """Pulse each member of the claimed thruster group and record the operator's observations.

    ``group`` is the claimed GroupHandle. ``prompt(message)`` waits for Enter, ``choose(title, options,
    shortcuts)`` returns an option, and ``emit(event, **details)`` records progress. Returns ``(drives,
    rotations, reversed)``: ``drives`` gives, per position FL, FR, RR, RL, the member (1-4, the group's
    order) that drove it; ``rotations`` maps each position to 'CW' or 'CCW', and ``reversed`` flags (FL, FR,
    RR, RL) the thrusters whose positive thrust points the wrong way. The group is neutral on every exit.
    """
    count = len(group.members)
    neutral = [0.0] * count

    def hold_for(efforts, seconds):
        with open_keys() as keys:
            hold(group, efforts, seconds, keys, clock)

    observations, rotations, flipped = {}, {}, set()
    try:
        hold_for(neutral, ARMING_SECONDS)
        for member, pin in enumerate(group.members, 1):
            prompt(f'Press Enter to pulse {pin.name} ({pin.spec.at}) at {effort:.0%}... ')
            efforts = list(neutral)
            efforts[member - 1] = effort
            emit('identification_start', pin=pin.name)
            hold_for(efforts, PULSE_SECONDS)
            hold_for(neutral, SETTLE_SECONDS)
            emit('identification_stop', pin=pin.name)

            remaining = tuple(p for p in POSITIONS if p not in observations.values())
            position = choose('Which thruster moved?', remaining,
                              {str(index + 1): index for index in range(len(remaining))})
            rotation = choose('Prop rotation (viewed from propeller toward motor)',
                              ('CCW', 'CW'), {'c': 0, 'w': 1})
            # Positive effort should push water aft at the bow thrusters and
            # forward at the stern ones (the mixer's sign convention).
            expected = 'aft' if position.startswith('f') else 'forward'
            if choose(f'Did positive local thrust point {expected}?',
                      ('yes', 'no'), {'y': 0, 'n': 1}) != 'yes':
                flipped.add(position)  # saved as a reversal, applied by the driver
            observations[member] = position
            rotations[position] = rotation
            emit('identification_result', pin=pin.name, position=position,
                 rotation=rotation, reversed=position in flipped,
                 rotation_view='from propeller toward motor')
    finally:
        group.safe()
    return (channel_map_from_observations(observations), rotations,
            tuple(position in flipped for position in POSITIONS))


def choose_mapping(choose, pin_map, group):
    """Enter the wiring by hand (no pulses): per position, the group member (1-4) that drives it now."""
    labels = [f'{name} ({pin_map.pins[name].at})' for name in group.pins]
    available, drives = list(range(1, len(labels) + 1)), []
    for position in POSITIONS:
        options = tuple(labels[member - 1] for member in available)
        chosen = choose(f'Which pin drives the {POSITION_NAMES[position]} thruster now?', options,
                        {str(index + 1): index for index in range(len(options))})
        member = available[options.index(chosen)]
        drives.append(member)
        available.remove(member)
    return tuple(drives)


def rewired(pin_map, group, drives):
    """A copy of ``pin_map.raw`` where the pin named for each position sits at the ``at`` of the member that
    drove it (``drives``, from identify_thrusters or choose_mapping); kind settings stay with the name."""
    raw = copy.deepcopy(pin_map.raw)
    pins = raw['pins']
    was = {name: pins[name]['at'] for name in group.pins}
    for name, member in zip(group.pins, drives):
        pins[name]['at'] = was[group.pins[member - 1]]
    return raw


def save_wiring(console, pin_map, group, drives, path, reversed=None):
    """Show the pin moves and the reversal, then on y write the pin map and the hardware config."""
    from tether import pinmap
    raw = rewired(pin_map, group, drives)
    moves = [f'{name}: {pin_map.pins[name].at} -> {raw["pins"][name]["at"]}'
             for name in group.pins if raw['pins'][name]['at'] != pin_map.pins[name].at]
    console.print('\n'.join(moves) if moves else 'every pin already drives its own thruster')
    if reversed is not None:
        console.print(f'reversed (FL, FR, RR, RL): {list(reversed)}')
    if not moves and reversed is None:
        return
    if console.input('Save this? [y/N] ').strip().lower() != 'y':
        return
    if moves:
        pinmap.save(pin_map, raw)
        console.print(f'Saved {pin_map.file}; commit it in the profiles repo')
    if reversed is not None:
        console.print(f'Saved {update_config({"reversed": list(reversed)}, path)}')


def main(args=None):
    from tether import claim, pinmap
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--manual', action='store_true',
                        help='enter the wiring by hand instead of pulsing the thrusters')
    parsed = configure_args(parser, args)
    console = Console()
    choose = lambda title, options, shortcuts: select_option(console, title, options, shortcuts)  # noqa: E731
    try:
        pin_map, group = thruster_group(parsed.hardware_config)
    except (pinmap.Error, ValueError) as error:
        console.print(f'[red]{error}[/]')
        return 1
    if parsed.manual:
        try:
            save_wiring(console, pin_map, group, choose_mapping(choose, pin_map, group), parsed.config)
        except (RuntimeError, KeyboardInterrupt) as error:
            console.print(f'[yellow]Stopped: {error or "interrupted"}; wiring unchanged.[/]')
        except (pinmap.Error, ValueError) as error:
            console.print(f'[red]Not saved: {error}[/]')
            return 1
        return 0
    console.print(Panel(
        'Boat secured; all propellers clear and submerged; power cutoff within reach.\n'
        'Each thruster pin is pulsed alone. Space, Q or Esc during a pulse returns to neutral.',
        title='Thruster wiring', style='yellow'))
    try:
        pins, handle = open_thrusters(parsed.hardware_config, pin_map)
    except (claim.Busy, OSError, ValueError) as error:
        console.print(f'[red]{error}[/]')
        return 1
    try:
        drives, rotations, reversed = identify_thrusters(handle, console.input, choose)
    except (RuntimeError, KeyboardInterrupt) as error:  # Cancelled is a RuntimeError
        console.print(f'[yellow]Stopped: {error or "interrupted"}; wiring unchanged.[/]')
        return 1
    finally:
        pins.close()
    console.print(f'Propeller rotations: {rotations}')
    try:
        save_wiring(console, pin_map, group, drives, parsed.config, reversed)
    except (pinmap.Error, ValueError) as error:
        console.print(f'[red]Not saved: {error}[/]')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
