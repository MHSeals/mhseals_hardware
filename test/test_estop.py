"""Remote e-stop: the RC stop edge cuts the power pin and latches until cleared or a new driver arms."""

from types import SimpleNamespace

import pytest

from mhseals_hardware.configuration import load_defaults
from mhseals_hardware.estop import RemoteEstop
from mhseals_hardware.outputs import open_thrusters, power_on
from pin_fixture import duties, fake_gpiod, thruster_map

ON, OFF = 2000, 1000      # stop channel: run, stop


MANUAL, HOLD, GUIDED = 1000, 1550, 2000   # mode switch (channel 8) positions


def frame(stop=ON, mode=MANUAL, surge=1500):
    """A valid frame: sticks centered, mode switch at MANUAL, channel 6 the stop switch."""
    channels = [1500] * 8
    channels[5], channels[7], channels[1] = stop, mode, surge
    return channels


@pytest.fixture
def line(monkeypatch):
    levels = []
    fake_gpiod(monkeypatch, levels)
    return levels


class Armed(SimpleNamespace):
    def close(self):
        self.pins.close()


def arm(tmp_path, enabled=True):
    """What a driver start does: claim the thruster group (power on at neutral), a new e-stop."""
    root = tmp_path / str(len(list(tmp_path.iterdir())))
    root.mkdir()
    pin_map, chips = thruster_map(root)
    pins, group = open_thrusters(load_defaults(), pin_map)
    return Armed(pins=pins, group=group, chips=chips), RemoteEstop(group, load_defaults(), enabled)


@pytest.fixture(autouse=True)
def _locks(monkeypatch, tmp_path):
    monkeypatch.setenv('TETHER_LOCKS', str(tmp_path / 'locks'))


def test_stop_edge_cuts_power_then_neutral_and_latches(tmp_path, line):
    outputs, estop = arm(tmp_path)
    assert line == [0, 1] and power_on(outputs.group)
    outputs.group.write([1700] * 4)
    assert not estop.rc(frame(ON), 1.0, 10)
    assert estop.rc(frame(OFF), 1.02, 20)
    assert line[-1] == 0 and not power_on(outputs.group)
    assert duties(outputs.chips) == ['1500000'] * 4
    assert estop.state() == {'enabled': True, 'latched': True,
                             'cause': 'rc-stop', 'since_ns': 20}
    assert outputs.group.power.held  # still held low, not released to float


def test_rc_returning_never_powers_on(tmp_path, line):
    outputs, estop = arm(tmp_path)
    estop.rc(frame(ON), 1.0, 0)
    estop.rc(frame(OFF), 1.02, 0)
    for step in range(10):     # switch back to run, toggle again, keep streaming
        estop.rc(frame(ON if step % 2 == 0 else OFF), 1.04 + step * 0.02, 0)
    assert line.count(1) == 1 and line[-1] == 0
    assert estop.latched and estop.state()['since_ns'] == 0


def test_clear_repowers_at_neutral_but_not_while_the_switch_is_down(tmp_path, line):
    outputs, estop = arm(tmp_path)
    assert estop.trip('operator', 1.0, 5)
    assert estop.clear()[0] and not estop.latched
    assert line[-1] == 1 and duties(outputs.chips) == ['1500000'] * 4
    estop.rc(frame(ON), 2.0, 0)
    estop.rc(frame(OFF), 2.02, 0)
    ok, message = estop.clear()
    assert not ok and 'switch' in message and estop.latched and line[-1] == 0
    estop.rc(frame(ON), 2.04, 0)                       # the switch back up
    assert estop.clear()[0] and line[-1] == 1


def test_a_driver_restart_restores_power(tmp_path, line):
    outputs, estop = arm(tmp_path)
    estop.rc(frame(ON), 1.0, 0)
    estop.rc(frame(OFF), 1.02, 0)
    outputs.close()            # the driver exits
    line.clear()
    outputs, estop = arm(tmp_path)
    assert line == [0, 1] and not estop.latched
    assert not estop.rc(frame(OFF), 2.0, 0)   # a switch already at stop is no edge
    assert power_on(outputs.group)


def test_invalid_frames_do_not_cut(tmp_path, line):
    """The mux's own rule: only a valid frame after a run frame is an edge."""
    outputs, estop = arm(tmp_path)
    estop.rc(frame(ON), 1.0, 0)
    assert not estop.rc(frame(OFF)[:3], 1.02, 0)          # too few channels
    garbled = frame(OFF)
    garbled[0] = 0
    estop.rc(frame(ON), 1.04, 0)
    assert not estop.rc(garbled, 1.06, 0)                 # out-of-range stick
    assert power_on(outputs.group) and not estop.latched


def test_disabled_keeps_power(tmp_path, line):
    outputs, estop = arm(tmp_path, enabled=False)
    estop.rc(frame(ON), 1.0, 0)
    assert not estop.rc(frame(OFF), 1.02, 0)
    assert power_on(outputs.group) and estop.state()['enabled'] is False


def test_failed_cut_still_latches_and_tries_neutral(tmp_path, line):
    outputs, estop = arm(tmp_path)
    outputs.group.write([1700] * 4)

    def broken(value):
        raise OSError('line busy')
    outputs.group.power.write = broken
    estop.rc(frame(ON), 1.0, 0)
    with pytest.raises(OSError):
        estop.rc(frame(OFF), 1.02, 0)
    assert estop.latched and duties(outputs.chips) == ['1500000'] * 4


def stream(estop, frames, start=1.0, step=0.05):
    """Feed frames 50 ms apart; return the time of the last one."""
    now = start
    for channels in frames:
        assert not estop.rc(channels, now, 0)
        now += step
    return now - step


def test_losing_rc_never_cuts(tmp_path, line):
    """RC in control (MANUAL), then gone or garbled: the mux falls through, power stays on."""
    outputs, estop = arm(tmp_path)
    now = stream(estop, [frame()] * 3)
    assert not estop.rc(frame()[:3], now + 0.05, 0)    # invalid frame
    assert not estop.rc([], now + 1.0, 0)              # no receiver
    assert power_on(outputs.group) and not estop.latched


def test_operator_trip_cuts_and_latches_whatever_rc_does(tmp_path, line):
    outputs, estop = arm(tmp_path, enabled=False)      # even with the RC cut off
    outputs.group.write([1700] * 4)
    assert estop.trip('operator', 1.0, 5)
    assert line[-1] == 0 and duties(outputs.chips) == ['1500000'] * 4
    assert estop.state()['cause'] == 'operator' and estop.state()['since_ns'] == 5
    stream(estop, [frame(ON), frame(OFF), frame(ON)] * 3, 2.0)
    assert line.count(1) == 1 and estop.cause == 'operator'


def test_neither_cut_overrides_or_undoes_the_other(tmp_path, line):
    outputs, estop = arm(tmp_path)
    estop.rc(frame(ON), 1.0, 1)
    estop.rc(frame(OFF), 1.02, 1)
    assert not estop.trip('operator', 1.1, 2)          # already off: keeps the RC cause
    assert estop.state()['cause'] == 'rc-stop' and estop.state()['since_ns'] == 1
    assert line.count(1) == 1 and line[-1] == 0


def test_heartbeat_flips_only_while_powered(tmp_path, line):
    outputs, estop = arm(tmp_path)
    power = outputs.group.power
    for _ in range(3):
        power.beat()
    assert line == [0, 1, 0, 1, 0] and power_on(outputs.group)
    estop.rc(frame(ON), 1.0, 0)
    estop.rc(frame(OFF), 1.02, 0)                      # cut: steady inactive, no more edges
    for _ in range(3):
        power.beat()
    assert line == [0, 1, 0, 1, 0, 0] and not power_on(outputs.group)


def test_the_estop_keeps_the_snapshot_channels_after_a_yaml_edit_on_disk(tmp_path):
    """The driver and the mux each read command_mux once from the same config."""
    from mhseals_hardware.configuration import load_config
    path = tmp_path / 'hardware.yaml'
    path.write_text('command_mux: {stop_ch: 6}\n')
    group = SimpleNamespace(power=None, safe=lambda: None)
    estop = RemoteEstop(group, load_config(path))
    path.write_text('command_mux: {stop_ch: 3}\n')  # an edit while running: the next start's
    assert not hasattr(estop, 'configure') and estop.rule.stop_ch == 6
    assert not estop.rc(frame(ON), 1.0, 10)
    assert estop.rc(frame(OFF), 1.02, 20) and estop.cause == 'rc-stop'  # channel 6 still cuts
