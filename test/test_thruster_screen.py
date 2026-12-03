"""The thrusters screen and `thrusters wiring` over a fake thruster group (pin_fixture): no hardware."""

import pytest
import yaml

from pin_fixture import duties, fake_gpiod, thruster_map


@pytest.fixture
def bench(tmp_path, monkeypatch):
    """(pin map, chips, power line levels, operator file): FR's ESC range is narrowed to 1200-1800."""
    from tether import pinmap
    monkeypatch.setenv('TETHER_LOCKS', str(tmp_path / 'locks'))
    operator = tmp_path / 'hardware.yaml'
    operator.write_text('{}\n')
    monkeypatch.setenv('MHSEALS_HARDWARE_CONFIG', str(operator))
    levels = []
    fake_gpiod(monkeypatch, levels)
    _, chips = thruster_map(tmp_path)
    pins_yaml = tmp_path / 'pins.yaml'
    pins_yaml.write_text(pins_yaml.read_text().replace(
        'thruster_fr: {at: main/2, kind: esc}', 'thruster_fr: {at: main/2, kind: esc, min: 1200, max: 1800}'))
    return pinmap.load(pins_yaml), chips, levels, operator


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def screen_on(bench):
    from rich.console import Console
    from mhseals_hardware.thruster_screen import Screen
    clock = Clock()
    console = Console(record=True, width=120, color_system=None)
    return Screen(console=console, clock=clock, pin_map=bench[0]), clock, console


def text(screen, console):
    console.print(screen.render())
    return console.export_text(clear=True)


def test_the_bar_is_centred_on_neutral_and_fills_toward_the_thrust(bench):
    from mhseals_hardware.thruster_screen import effort_bar, effort_text, pulse_effort
    assert effort_bar(0.0, 4) == '····│····'
    assert effort_bar(0.5, 4) == '····│██··'
    assert effort_bar(-1.0, 4) == '████│····'
    assert [effort_text(e) for e in (0.0, 0.5, -1.0, -0.62)] == ['   0%', ' +50%', '-100%', ' -62%']
    fr = bench[0].pins['thruster_fr']                    # 1200-1500-1800
    assert [pulse_effort(p, fr) for p in (1500, 1650, 1200, 2000)] == [0.0, 0.5, -1.0, 1.0]


def test_rows_show_each_pin_and_the_first_pulse_claims_the_group_and_waits_for_arming(bench):
    pin_map, chips, levels, _ = bench
    screen, clock, console = screen_on(bench)
    lines = text(screen, console).splitlines()
    rows = [line.lstrip(' ›').split() for line in lines]
    assert [row[1:3] for row in rows if row[:1] in (['FL'], ['FR'], ['RR'], ['RL']) and row[1] != 'selected:'] == [
        ['thruster_fl', 'main/1'], ['thruster_fr', 'main/2'], ['thruster_rr', 'main/3'], ['thruster_rl', 'main/4']]
    assert levels == [] and screen.group is None
    screen.key('right')                                  # claims: power on, neutral, arming
    assert levels == [0, 1] and duties(chips) == ['1500000'] * 4 and 'arming' in screen.message
    clock.now = 10.0
    screen.key('right')
    assert duties(chips) == ['1510000', '1500000', '1500000', '1500000']
    assert '1510 µs' in text(screen, console)            # the readback column, from the pin
    screen.close()
    assert levels[-1] == 'release' and 0 in levels[-3:]


def test_presets_limits_and_neutral_use_each_pins_own_range_and_the_reversal(bench):
    pin_map, chips, levels, _ = bench
    screen, clock, _ = screen_on(bench)
    screen.key('m')                                      # m claims too
    clock.now = 10.0
    screen.key('down')                                   # FR: 1200-1800
    screen.key('x')
    assert duties(chips)[1] == '1800000'
    screen.key('z')
    assert duties(chips)[1] == '1200000'
    screen.key('r')
    screen.key('f')                                      # +25% reversed: below neutral
    assert duties(chips)[1] == '1425000'
    for _ in range(3):
        screen.key('down')                               # ALL
    screen.key('x')
    assert duties(chips) == ['1900000', '1800000', '1900000', '1900000']
    screen.key('0')
    assert duties(chips) == ['1500000'] * 4
    screen.close()


def test_m_cuts_power_and_a_cut_group_takes_no_pulse(bench):
    pin_map, chips, levels, _ = bench
    screen, clock, _ = screen_on(bench)
    screen.key('m')
    clock.now = 10.0
    screen.key('m')
    assert levels[-1] == 0 and screen.message == 'power off'
    screen.key('right')
    assert duties(chips)[0] == '1500000' and 'power is off' in screen.message
    screen.key('m')
    assert levels[-1] == 1 and screen.arming_left() > 0
    screen.close()


def test_a_held_group_is_a_message_not_a_traceback(bench):
    from tether import claim
    other = claim.claim(bench[0], ['thrusters'])         # another program holds the pins
    try:
        screen, _, console = screen_on(bench)
        screen.key('right')
        assert screen.group is None and 'held by' in screen.message
        assert 'held by' in text(screen, console)
    finally:
        other.close()


def test_s_saves_reversed_to_the_operator_file_only(bench):
    *_, operator = bench
    screen, _, console = screen_on(bench)
    screen.key('s')
    assert screen.message == 'nothing to save'
    screen.key('down')
    screen.key('r')
    screen.key('s')
    assert yaml.safe_load(operator.read_text()) == {'reversed': [False, True, False, False]}
    assert 'saved reversed' in screen.message and screen.group is None


# thrusters wiring

def test_wiring_pulses_each_member_alone_then_moves_the_pins_in_the_pin_map(bench, monkeypatch):
    """Members 1-4 drove FR, FL, RL, RR: thruster_fl must move to where thruster_fr is, and so on."""
    from contextlib import nullcontext
    from tether import pinmap
    from rich.console import Console
    from mhseals_hardware import identification as ident
    from mhseals_hardware.outputs import open_thrusters
    from mhseals_hardware.configuration import load_defaults
    pin_map, *_, operator = bench
    monkeypatch.setattr(ident, 'ARMING_SECONDS', 0)
    monkeypatch.setattr(ident, 'PULSE_SECONDS', 0)
    monkeypatch.setattr(ident, 'SETTLE_SECONDS', 0)
    pins, group = open_thrusters(load_defaults(), pin_map)
    keys = type('Keys', (), {'read': lambda self, timeout: None})()
    answers = iter(['fr', 'CW', 'yes', 'fl', 'CCW', 'no', 'rl', 'CW', 'yes', 'rr', 'CCW', 'yes'])
    try:
        drives, rotations, flipped = ident.identify_thrusters(
            group, lambda message: None, lambda title, options, shortcuts: next(answers),
            open_keys=lambda: nullcontext(keys), effort=0.15)
    finally:
        pins.close()
    assert drives == (2, 1, 4, 3) and flipped == (True, False, False, False)   # FL answered no
    assert rotations == {'fr': 'CW', 'fl': 'CCW', 'rl': 'CW', 'rr': 'CCW'}

    raw = ident.rewired(pin_map, pin_map.groups['thrusters'], drives)
    assert {n: raw['pins'][n]['at'] for n in pin_map.groups['thrusters'].pins} == {
        'thruster_fl': 'main/2', 'thruster_fr': 'main/1', 'thruster_rr': 'main/4', 'thruster_rl': 'main/3'}
    assert raw['pins']['thruster_fr']['max'] == 1800  # kind settings stay with the name
    assert pin_map.raw['pins']['thruster_fl']['at'] == 'main/1'   # the loaded map is untouched

    console = Console(record=True, width=120, color_system=None)
    console.input = lambda prompt: 'y'
    ident.save_wiring(console, pin_map, pin_map.groups['thrusters'], drives, None, flipped)
    saved = pinmap.load(pin_map.file)
    assert [saved.pins[n].at for n in ('thruster_fl', 'thruster_fr', 'thruster_rr', 'thruster_rl')] == [
        'main/2', 'main/1', 'main/4', 'main/3']
    assert yaml.safe_load(operator.read_text()) == {'reversed': [True, False, False, False]}


def test_each_pulse_drives_one_member_only(bench, monkeypatch):
    from contextlib import nullcontext
    from mhseals_hardware import identification as ident
    from mhseals_hardware.configuration import load_defaults
    from mhseals_hardware.outputs import open_thrusters
    written = []
    pins, group = open_thrusters(load_defaults(), bench[0])
    real = group.effort
    group.effort = lambda efforts: (written.append(list(efforts)), real(efforts))
    keys = type('Keys', (), {'read': lambda self, timeout: None})()
    for name in ('ARMING_SECONDS', 'PULSE_SECONDS', 'SETTLE_SECONDS'):
        monkeypatch.setattr(ident, name, 0)
    answers = iter(['fl', 'CW', 'yes', 'fr', 'CW', 'yes', 'rr', 'CW', 'yes', 'rl', 'CW', 'yes'])
    try:
        drives, _, _ = ident.identify_thrusters(group, lambda m: None, lambda *a: next(answers),
                                                open_keys=lambda: nullcontext(keys), clock=lambda: 0.0)
    finally:
        pins.close()
    assert drives == (1, 2, 3, 4)
    assert [w for w in written if any(w)] == [[0.15 if i == m else 0.0 for i in range(4)] for m in range(4)]


def test_manual_wiring_picks_a_pin_per_position(bench):
    from mhseals_hardware.identification import choose_mapping, rewired
    pin_map = bench[0]
    group = pin_map.groups['thrusters']
    picks = iter(['thruster_rl (main/4)', 'thruster_fl (main/1)', 'thruster_fr (main/2)', 'thruster_rr (main/3)'])
    drives = choose_mapping(lambda title, options, shortcuts: next(picks), pin_map, group)
    assert drives == (4, 1, 2, 3)
    assert rewired(pin_map, group, drives)['pins']['thruster_fl']['at'] == 'main/4'
