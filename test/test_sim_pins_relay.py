"""The sim relay: what any program holds on the virtual thruster pins becomes the sim's pulses."""

import pytest

pytest.importorskip('tether')

from tether import claim, pinmap  # noqa: E402
from tether.drivers import virtual  # noqa: E402

from mhseals_hardware.sim_pins_relay import pulses, virtual_group  # noqa: E402

VIRTUAL = """boards:
  main: {type: virtual}
pins:
  thruster_fl: {at: main/1, kind: esc}
  thruster_fr: {at: main/2, kind: esc}
  thruster_rr: {at: main/3, kind: esc}
  thruster_rl: {at: main/4, kind: esc}
groups:
  thrusters: {pins: [thruster_fl, thruster_fr, thruster_rr, thruster_rl]}
"""


@pytest.fixture
def pin_map(tmp_path, monkeypatch):
    monkeypatch.setenv('TETHER_LOCKS', str(tmp_path / 'locks'))
    (tmp_path / 'pins.yaml').write_text(VIRTUAL)
    virtual.LINES.clear()
    return pinmap.load(str(tmp_path / 'pins.yaml'))


def test_relays_what_a_tether_test_holds(pin_map):
    found = virtual_group({'group': 'thrusters'}, pin_map)
    assert found is not None
    _, group = found
    assert pulses(pin_map, group, virtual.peek) is None            # nothing written yet: publish nothing
    held = claim.claim(pin_map, ['thrusters'])
    held.group('thrusters').write([1600, 1600, 1600, 1600])
    assert pulses(pin_map, group, virtual.peek) == [1600, 1600, 1600, 1600]
    held.close()
    assert pulses(pin_map, group, virtual.peek) == [1500, 1500, 1500, 1500]   # released at neutral

