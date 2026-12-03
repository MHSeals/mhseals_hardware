"""A thruster pin map on fake sysfs PWM controllers and a fake libgpiod power line, for driver-level tests."""

from types import SimpleNamespace
import sys

GROUP = """boards:
  main: {{type: fake-board}}
pins:
  thruster_fl: {{at: main/1, kind: esc}}
  thruster_fr: {{at: main/2, kind: esc}}
  thruster_rr: {{at: main/3, kind: esc}}
  thruster_rl: {{at: main/4, kind: esc}}
{power}groups:
  thrusters: {{pins: [thruster_fl, thruster_fr, thruster_rr, thruster_rl]{power_ref}}}
"""


def fake_chip(root, number):
    pwm = root / f'pwmchip{number}' / 'pwm0'
    pwm.mkdir(parents=True)
    for name in ('enable', 'duty_cycle', 'period', 'polarity'):
        (pwm / name).write_text('0', encoding='ascii')
    return pwm.parent


def fake_gpiod(monkeypatch, levels, offset=29):
    """A libgpiod 2 bank recording every level driven on the power line."""
    class Request:
        def set_value(self, line, value):
            levels.append(value)

        def release(self):
            levels.append('release')

    class Chip:
        def __init__(self, path):
            pass

        def request_lines(self, **kwargs):
            levels.append(kwargs['config'][offset].output_value)
            return Request()

        def close(self):
            pass

    monkeypatch.setitem(sys.modules, 'gpiod', SimpleNamespace(
        Chip=Chip, LineSettings=SimpleNamespace,
        line=SimpleNamespace(Value=SimpleNamespace(ACTIVE=1, INACTIVE=0),
                             Direction=SimpleNamespace(OUTPUT=3))))


def thruster_map(root, power=True, heartbeat=0):
    """(pin map, chips): four ESC pins on fake PWM controllers under ROOT and, with POWER, a switch on a fake
    GPIO bank (set TETHER_LOCKS to a test directory first)."""
    from tether import pinmap
    chips = [fake_chip(root / 'sys', n) for n in range(4)]
    lines = ['driver: linux', 'pins:']
    lines += [f"  '{n}': {{pwm: {{chip: {chip}, channel: 0}}}}" for n, chip in enumerate(chips, 1)]
    lines.append("  '9': {gpio: {bank: /dev/gpiochip5, line: 29}}")
    (root / 'boards').mkdir(exist_ok=True)
    (root / 'boards' / 'fake-board.yaml').write_text('\n'.join(lines) + '\n')
    (root / 'pins.yaml').write_text(GROUP.format(
        power=f'  thruster_power: {{at: main/9, kind: switch, heartbeat: {heartbeat}}}\n' if power else '',
        power_ref=', power: thruster_power' if power else ''))
    return pinmap.load(root / 'pins.yaml'), chips


def duties(chips):
    return [(chip / 'pwm0' / 'duty_cycle').read_text() for chip in chips]
