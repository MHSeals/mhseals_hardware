"""The thrusters' pins: the config's ``group`` of the robot's pin map, claimed through tether.

The group lists four ESC pins in the mixer's canonical order FL, FR, RR, RL and, optionally, the switch that
powers the ESCs. Which board and physical pin each one is (an ODROID header, a microcontroller, a simulator's
virtual board) is the pin map's business, never this package's.
"""

from mhseals_hardware.thruster_mixer import POSITIONS


def thruster_group(config, pin_map=None):
    """(pin map, group) for ``config['group']``, checked: four esc pins and at most a switch for power."""
    from tether import pinmap
    pin_map = pin_map or pinmap.load()
    group = pin_map.groups.get(config['group'])
    if group is None:
        raise ValueError(f'pin map {pin_map.file} has no group {config["group"]!r} '
                         f'(groups: {", ".join(pin_map.groups) or "none"}; astro tether list)')
    kinds = [pin_map.pins[name].kind.name for name in group.pins]
    if len(kinds) != len(POSITIONS) or set(kinds) != {'esc'}:
        raise ValueError(f'group {group.name} must list {len(POSITIONS)} esc pins (FL, FR, RR, RL), '
                         f'not {", ".join(f"{n} ({k})" for n, k in zip(group.pins, kinds))}')
    return pin_map, group


def open_thrusters(config, pin_map=None):
    """Claim the thruster group: (Pins, GroupHandle), every ESC at neutral and the power on."""
    from tether import claim
    pin_map, group = thruster_group(config, pin_map)
    pins = claim.claim(pin_map, [group.name])
    return pins, pins.group(group.name)


def power_on(group):
    """True while the group's power pin is held and on (False without one)."""
    power = group.power
    return bool(power is not None and power.held and power.value)


def power_state(group):
    return 'none' if group.power is None else 'on' if power_on(group) else 'off'
