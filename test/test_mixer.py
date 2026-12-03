"""Tests for the planar thruster mixer and canonical output mapping."""

from pathlib import Path

import pytest
import yaml

from mhseals_hardware.keyboard import decode_key
from mhseals_hardware.thruster_mixer import (
    channel_map_from_observations,
    map_channels,
    mix_thrusters,
    validate_channel_map,
    validate_mixer,
)



def test_surge_order():
    assert mix_thrusters(1.0, 0.0, 0.0) == [-1.0, -1.0, 1.0, 1.0]


def test_sway_order():
    assert mix_thrusters(0.0, 1.0, 0.0) == [1.0, -1.0, -1.0, 1.0]


def test_yaw_order():
    assert mix_thrusters(0.0, 0.0, 1.0) == [1.0, -1.0, 1.0, -1.0]


def test_combined_command_is_desaturated():
    outputs = mix_thrusters(1.0, 1.0, 1.0)
    assert max(abs(output) for output in outputs) == 1.0


def test_custom_matrix_is_used():
    mixer = validate_mixer(range(12))
    assert mix_thrusters(1.0, 0.0, 0.0, mixer) == [
        0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0]


def test_channel_map_reorders_canonical_values():
    channel_map = validate_channel_map([2, 4, 1, 3])
    assert map_channels(['FL', 'FR', 'RR', 'RL'], channel_map) == [
        'RR', 'FL', 'RL', 'FR']


def test_identification_observations_are_inverted():
    observations = {1: 'rr', 2: 'fl', 3: 'rl', 4: 'fr'}
    assert channel_map_from_observations(observations) == (2, 4, 1, 3)


@pytest.mark.parametrize('values', ([1, 2, 3], [1, 1, 3, 4]))
def test_invalid_channel_map_is_rejected(values):
    with pytest.raises(ValueError):
        validate_channel_map(values)


@pytest.mark.parametrize('values', ([0.0] * 11, [0.0] * 11 + [float('inf')]))
def test_invalid_matrix_is_rejected(values):
    with pytest.raises(ValueError):
        validate_mixer(values)


@pytest.mark.parametrize(('sequence', 'expected'), (
    (b'\x1b[A', 'up'),
    (b'\x1bOB', 'down'),
    (b'\x1b[C', 'right'),
    (b'\r', 'enter'),
    (b'1', '1'),
))
def test_terminal_keys_are_decoded(sequence, expected):
    assert decode_key(sequence) == expected


def test_pulses_flip_reversed_thrusters_and_follow_the_channel_map():
    import pytest
    from mhseals_hardware.thruster_mixer import (
        THRUSTER_MIXER, thruster_pulses, validate_reversed,
    )
    surge = thruster_pulses((0.25, 0, 0), THRUSTER_MIXER, (1, 2, 3, 4))
    assert surge == [1400, 1400, 1600, 1600]
    flipped = thruster_pulses((0.25, 0, 0), THRUSTER_MIXER, (2, 1, 3, 4),
                              (True, False, False, False))
    assert flipped == [1400, 1600, 1600, 1600]  # FL now on output 2, flipped to 1600
    with pytest.raises(ValueError):
        validate_reversed([True, False, False])
    with pytest.raises(ValueError):
        validate_reversed([1, 0, 0, 0])


def test_decoupling_is_applied_before_the_mix():
    import pytest
    from mhseals_hardware.thruster_mixer import (
        IDENTITY, THRUSTER_MIXER, decouple, thruster_pulses, validate_decoupling,
    )
    assert decouple((0.3, -0.2, 0.1)) == (0.3, -0.2, 0.1)
    plain = thruster_pulses((0.25, 0, 0), THRUSTER_MIXER, (1, 2, 3, 4))
    assert thruster_pulses((0.25, 0, 0), THRUSTER_MIXER, (1, 2, 3, 4), decoupling=IDENTITY) == plain
    # Surge also asks for a little counter-yaw: FL and RR lose, FR and RL gain.
    corrected = validate_decoupling([1, 0, 0, 0, 1, 0, -0.2, 0, 1])
    assert decouple((0.25, 0, 0), corrected) == pytest.approx((0.25, 0, -0.05))
    assert thruster_pulses((0.25, 0, 0), THRUSTER_MIXER, (1, 2, 3, 4),
                           decoupling=corrected) == [1380, 1420, 1580, 1620]
    for bad in ([1] * 8, [float('nan')] + [0] * 8, [1, 0, 0, 0, 1, 0, 2.5, 0, 1],
                [1, 0, 0, 0, -1, 0, 0, 0, 1], [1, 0, 0, 0, 1, 0, 0, 0, 0], [True] + [0] * 8):
        with pytest.raises(ValueError):
            validate_decoupling(bad)


def test_negative_decoupling_takes_the_column_of_an_axis_commanded_below_zero():
    from mhseals_hardware.thruster_mixer import decouple
    # Yaw trim only while moving forward or left: positive surge/sway columns carry it.
    positive = ((1, 0, 0), (0, 1, 0), (-.1, .2, 1))
    negative = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    assert decouple((.8, 0, 0), positive, negative) == pytest.approx((.8, 0, -.08))
    assert decouple((-.8, 0, 0), positive, negative) == pytest.approx((-.8, 0, 0))
    assert decouple((0, .5, 0), positive, negative) == pytest.approx((0, .5, .1))
    assert decouple((0, -.5, .3), positive, negative) == pytest.approx((0, -.5, .3))
    assert decouple((.8, -.5, 0), positive, None) == decouple((.8, -.5, 0), positive)


def test_huge_finite_commands_saturate_instead_of_overflowing_to_nan():
    from mhseals_hardware.thruster_mixer import THRUSTER_MIXER, thruster_pulses
    for command in ((1e308, 0, 1e308), (1e308, -1e308, 0), (0, 0, -1e308)):
        pulses = thruster_pulses(command, THRUSTER_MIXER, (1, 2, 3, 4))
        assert all(isinstance(p, int) and 1100 <= p <= 1900 for p in pulses)
    assert thruster_pulses((1e308, 0, 0), THRUSTER_MIXER, (1, 2, 3, 4)) == \
        thruster_pulses((1, 0, 0), THRUSTER_MIXER, (1, 2, 3, 4))


def _wrench(efforts, ratio):
    """Planar wrench of an X layout matching THRUSTER_MIXER, thrust e|e|, reverse weaker."""
    return _wrench_of([e * abs(e) * (ratio if e < 0 else 1.0) for e in efforts])


def _wrench_of(thrusts):
    import math
    # Unit thrust direction (x, y) and position for FL, FR, RR, RL, positive effort.
    layout = (((-1, 1), (0.27, 0.34)), ((-1, -1), (0.27, -0.34)),
              ((1, -1), (-0.27, -0.34)), ((1, 1), (-0.27, 0.34)))
    total = [0.0, 0.0, 0.0]
    for thrust, ((dx, dy), (px, py)) in zip(thrusts, layout):
        force = thrust / math.sqrt(2)
        total[0] += force * dx
        total[1] += force * dy
        total[2] += force * (px * dy - py * dx)
    return total


@pytest.mark.parametrize('axis', range(3))
@pytest.mark.parametrize('value', (-1.0, -0.4, 0.25, 1.0))
def test_single_axis_output_is_the_linear_mix(axis, value):
    command = [0.0, 0.0, 0.0]
    command[axis] = value
    expected = [sum(gain * part for gain, part in zip(row, command)) for row in
                __import__('mhseals_hardware.thruster_mixer', fromlist=['x']).THRUSTER_MIXER]
    assert mix_thrusters(*command, reverse_ratio=(0.78,) * 4) == pytest.approx(expected)


@pytest.mark.parametrize('surge,sway', [(0.42, 0.42), (0.52, 0.3), (-0.3, 0.5), (0.2, -0.6)])
def test_combined_command_is_the_sum_of_single_axis_wrenches(surge, sway):
    import math
    ratio = 0.78
    alone = [_wrench(mix_thrusters(surge, 0, 0, reverse_ratio=(ratio,) * 4), ratio),
             _wrench(mix_thrusters(0, sway, 0, reverse_ratio=(ratio,) * 4), ratio)]
    expected = [a + b for a, b in zip(*alone)]
    wrench = _wrench(mix_thrusters(surge, sway, 0, reverse_ratio=(ratio,) * 4), ratio)
    assert wrench == pytest.approx(expected, abs=1e-9)
    assert abs(wrench[2]) < 1e-9  # a diagonal does not turn the boat
    # Summing efforts (the old mixer) turns the boat and bends the direction.
    linear = _wrench([sum(g * c for g, c in zip(row, (surge, sway, 0))) for row in
                      ((-1, 1, 1), (-1, -1, -1), (1, -1, 1), (1, 1, -1))], ratio)
    assert abs(linear[2]) > 0.01 or abs(math.atan2(linear[1], linear[0]) -
                                         math.atan2(expected[1], expected[0])) > 0.05


def test_saturated_combined_command_keeps_the_wrench_direction():
    import math
    ratio = 0.78
    outputs = mix_thrusters(1.0, 1.0, 0.5, reverse_ratio=(ratio,) * 4)
    assert max(abs(output) for output in outputs) == pytest.approx(1.0)
    alone = [_wrench(mix_thrusters(*command, reverse_ratio=(ratio,) * 4), ratio)
             for command in ((1, 0, 0), (0, 1, 0), (0, 0, 0.5))]
    expected = [sum(parts) for parts in zip(*alone)]
    wrench = _wrench(outputs, ratio)
    scale = wrench[0] / expected[0]
    assert 0 < scale < 1 and wrench == pytest.approx([scale * v for v in expected])


def test_reverse_ratio_follows_a_flipped_thruster():
    # Mounted backwards, a thruster's weak side (below 1500 us) is its positive effort.
    from mhseals_hardware.thruster_mixer import THRUSTER_MIXER, thruster_pulses
    ratio = 0.78
    pulses = thruster_pulses((0.4, 0.3, 0), THRUSTER_MIXER, (1, 2, 3, 4), (True,) * 4,
                             reverse_ratio=ratio)
    # Pulse side sets the strength; the flip sets the canonical direction.
    thrust = [-(p - 1500) * abs(p - 1500) / 400 ** 2 * (ratio if p < 1500 else 1.0)
              for p in pulses]
    assert abs(_wrench_of(thrust)[2]) < 0.01


def test_reverse_ratio_is_validated():
    from mhseals_hardware.thruster_mixer import validate_reverse_ratio
    assert validate_reverse_ratio(1) == 1.0 and validate_reverse_ratio(0.5) == 0.5
    schema = yaml.safe_load((Path(__file__).parents[1] / 'config/schema.yaml').read_text())
    assert schema['reverse_thrust_ratio']['range'] == [0.5, 1.0]
    for bad in (0.0, 0.49, -0.5, 1.5, True, float('nan'), '0.8'):
        with pytest.raises(ValueError):
            validate_reverse_ratio(bad)


def _main_pulses(command, mixer, channel_map, reversed, decoupling, negative):
    """Main's mixing: sum efforts per thruster, desaturate, flip, pulse, route."""
    from mhseals_hardware.thruster_mixer import decouple, effort_to_pulse, map_channels
    part = decouple(command, decoupling, negative)
    efforts = [sum(g * p for g, p in zip(row, part)) for row in mixer]
    peak = max(1.0, *(abs(e) for e in efforts))
    efforts = [-e / peak if flip else e / peak for e, flip in zip(efforts, reversed)]
    return map_channels([effort_to_pulse(e) for e in efforts], channel_map)


_COUPLED = ((1.0, 0.1, -0.05), (0.08, 0.9, 0.12), (-0.03, 0.2, 1.1))
_COUPLED_NEG = ((0.85, -0.1, 0.07), (0.2, 1.2, -0.15), (0.05, 0.04, 0.8))
_REVERSED = (True, False, True, False)
_CHANNELS = (3, 1, 4, 2)


@pytest.mark.parametrize('ratio', (1.0, 0.78))
@pytest.mark.parametrize('axis', range(3))
def test_single_axis_pulses_match_the_sum_before_curve_mix(axis, ratio):
    from mhseals_hardware.thruster_mixer import THRUSTER_MIXER, thruster_pulses
    for step in range(-200, 201):
        command = [0.0, 0.0, 0.0]
        command[axis] = step / 200 * 1.2
        assert thruster_pulses(command, THRUSTER_MIXER, _CHANNELS, _REVERSED, _COUPLED,
                               _COUPLED_NEG, ratio) == _main_pulses(
            [max(-1.0, min(1.0, c)) for c in command], THRUSTER_MIXER, _CHANNELS, _REVERSED,
            _COUPLED, _COUPLED_NEG), (axis, command)


@pytest.mark.parametrize('zero', (0.0, -0.0))
def test_zero_command_is_neutral_on_every_channel(zero):
    from mhseals_hardware.thruster_mixer import THRUSTER_MIXER, thruster_pulses
    assert thruster_pulses((zero,) * 3, THRUSTER_MIXER, _CHANNELS, _REVERSED, _COUPLED,
                           _COUPLED_NEG, 0.78) == [1500] * 4


def test_shipped_reverse_ratio_is_off():
    import yaml
    from pathlib import Path
    default = Path(__file__).resolve().parent.parent / 'config' / 'default.yaml'
    assert yaml.safe_load(default.read_text())['reverse_thrust_ratio'] == 1.0


def test_mix_stages_are_the_driver_path_and_mix_prints_them():
    from mhseals_hardware.configuration import load_defaults
    from mhseals_hardware.mix import render
    from mhseals_hardware.thruster_mixer import THRUSTER_MIXER, mix_stages, thruster_pulses
    command = (0.9, -0.8, 0.7)
    stages = mix_stages(command, THRUSTER_MIXER, (2, 1, 4, 3), (True, False, False, False),
                        reverse_ratio=0.8)
    assert stages['outputs'] == thruster_pulses(command, THRUSTER_MIXER, (2, 1, 4, 3),
                                                (True, False, False, False), reverse_ratio=0.8)
    assert stages['columns'] == ['C', 'C-', 'C'] and stages['peak'] > 1
    assert stages['effort'] == pytest.approx([raw / stages['peak'] for raw in stages['raw']])
    text = '\n'.join(render((0.5, 0, 0), load_defaults()))
    assert 'FL, FR, RR, RL (us): 1300 1300 1700 1700' in text


def test_single_thruster_runs_one_output_through_the_wiring_and_flips():
    from mhseals_hardware.thruster_mixer import SINGLE_MAX, single_pulses
    # FR (canonical 1) on physical output 3, reversed: its forward thrust is a pulse below 1500
    pulses = single_pulses(1, 0.3, (1, 3, 2, 4), (False, True, False, False))
    assert pulses == [1500, 1500, 1380, 1500]
    assert single_pulses(0, 5.0, (1, 2, 3, 4))[0] == round(1500 + 400 * SINGLE_MAX)   # capped


def test_single_thruster_only_while_nothing_else_drives():
    from mhseals_hardware.thruster_mixer import single_allowed
    idle = {'input': 'idle', 'hold': None}
    assert single_allowed((0.0, 0.0, 0.0), idle, 0.1)
    assert single_allowed((0.0, 0.0, 0.0), {'input': 'manual'}, 0.1)
    assert not single_allowed((0.2, 0.0, 0.0), idle, 0.1)                  # something drives
    assert not single_allowed((0.0, 0.0, 0.0), {'input': 'rc'}, 0.1)       # the remote has it
    assert not single_allowed((0.0, 0.0, 0.0), {'input': 'auto'}, 0.1)
    assert not single_allowed((0.0, 0.0, 0.0), {'input': 'idle', 'hold': {'by': 'rc'}}, 0.1)
    assert not single_allowed((0.0, 0.0, 0.0), idle, 0.5)                  # stale
    assert not single_allowed((0.0, 0.0, 0.0), None, 0.1)                  # mux state unknown
