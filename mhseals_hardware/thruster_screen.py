"""`thrusters` (also `thrusters test`, `thrusters config`): drive each thruster of the pin map's group by hand.

One row per thruster (FL FR RR RL, the group's member order) shows its pin, where the pin map puts it, its
reversal, the commanded pulse with its effort and a strength bar, and the pulse read back from the pin. The
first pulse claims the group (power on, every ESC held at neutral while it arms). ``reversed`` saves to the
operator file. Moving a pin is `astro tether`; stopping another holder is `astro tether free`. Quitting leaves
every ESC neutral and the power off.
"""

import signal
import time

from rich.console import Console, Group
from rich.live import Live
from rich.table import Table
from rich.text import Text

from mhseals_hardware.configuration import load_config, update_config
from mhseals_hardware.outputs import open_thrusters, power_on, power_state, thruster_group
from mhseals_hardware.thruster_mixer import POSITIONS

ARMING_SECONDS = 3.0   # ESCs need uninterrupted neutral after power-up before they take throttle
PRESET = 0.25          # f/b effort
BAR_HALF = 8           # bar cells each side of neutral
REFRESH_HZ = 10
# The look, mirrored from astro_dock's tools/astro/style.py (this package cannot import it): the selected
# row is a marker plus bold, its name in the one accent colour; descriptions and key names' actions dim.
MARK, ACCENT = '›', 'cyan'
BAR = {'track': '·', 'fill': '█', 'centre': '│'}   # the strength bar's one glyph set
# The key help, one labelled line per group: (key, what it does).
KEYS = (('Drive', (('↑↓', 'select row'), ('←→', '±10µs'), ('[ ]', '±1µs'), ('f/b', '±25%'), ('0', 'neutral'),
                   ('z/x', 'min/max'))),
        ('Setup', (('r', 'reversed'), ('s', 'save reversed'))),
        ('Power', (('m', 'power on/off'), ('q', 'quit (neutral, power off)'))),
        ('Pins', (('astro tether', 'moves a pin'), ('astro tether free', 'stops another holder'))))


# Pure parts.

def pulse_effort(pulse, pin):
    """A pulse as -1..1 of its pin's range: linear on each side of the pin's safe (neutral) pulse."""
    centre = pin.kind.safe(pin.params)
    span = (pin.params['max'] - centre) if pulse >= centre else (centre - pin.params['min'])
    return max(-1.0, min(1.0, (pulse - centre) / span)) if span else 0.0


def effort_bar(effort, half=BAR_HALF):
    """``-100 % … 0 … +100 %`` as ``half`` cells each side of a centre tick: reverse fills left, forward
    right, the rest a dotted track (one glyph set, BAR)."""
    cells = round(abs(effort) * half)
    track, fill = BAR['track'], BAR['fill']
    left = track * (half - cells) + fill * cells if effort < 0 else track * half
    right = fill * cells + track * (half - cells) if effort > 0 else track * half
    return left + BAR['centre'] + right


def effort_text(effort):
    """An effort right-aligned in five cells: ``+50%``, ``-100%``, ``0%`` at neutral."""
    percent = round(effort * 100)
    return f'{percent:+d}%'.rjust(5) if percent else '0%'.rjust(5)


def styled_bar(effort, half=BAR_HALF):
    """effort_bar as rich Text: the track dim, the fill bold, the centre tick plain."""
    text = Text()
    for glyph in effort_bar(effort, half):
        text.append(glyph, style='dim' if glyph == BAR['track'] else 'bold' if glyph == BAR['fill'] else None)
    return text


def key_line(pairs):
    """``key action`` pairs as rich Text: the key bold, its action dim, two spaces between."""
    text = Text()
    for i, (key, action) in enumerate(pairs):
        text.append('  ' if i else '')
        text.append(key, style='bold')
        text.append(' ' + action, style='dim')
    return text


def key_help():
    """The key help, one line per group, its label first (``Drive:  ↑↓ select row  …``), as rich Text."""
    width = max(len(label) for label, _ in KEYS) + 1
    lines = []
    for label, pairs in KEYS:
        line = Text()
        line.append(f'{label + ":":<{width}} ', style='bold')
        lines.append(line + key_line(pairs))
    return lines


# The screen.

class Screen:
    """State and keys of the thrusters screen; ``render`` draws it, ``key`` acts on one key."""

    def __init__(self, console=None, clock=time.monotonic, pin_map=None):
        self.console = console or Console()
        self.clock = clock
        self.config = load_config()
        self.pin_map, spec = thruster_group(self.config, pin_map)
        self.specs = [self.pin_map.pins[name] for name in spec.pins]    # FL, FR, RR, RL
        self.saved = list(self.config['reversed'])
        self.reversed = list(self.saved)
        self.pulses = [self.neutral(i) for i in range(len(self.specs))]
        self.selected = 0                    # 0-3 a thruster (POSITIONS), 4 all
        self.pins = self.group = None        # the claim, once a key drives
        self.armed_at = None
        self.message = ''

    def neutral(self, index):
        pin = self.specs[index]
        return pin.kind.safe(pin.params)

    # The group.

    def arming_left(self):
        return 0.0 if self.armed_at is None else max(0.0, self.armed_at - self.clock())

    def open_group(self):
        """True once the group is claimed (power on, neutral); the ESCs then arm for ARMING_SECONDS."""
        if self.group is not None:
            return True
        from tether import claim
        try:
            self.pins, self.group = open_thrusters(self.config, self.pin_map)
        except claim.Busy as error:
            self.message = str(error)
            return False
        except (OSError, ValueError) as error:
            self.message = f'cannot open the thrusters: {error}'
            return False
        self.pulses = [self.neutral(i) for i in range(len(self.specs))]
        self.armed_at = self.clock() + ARMING_SECONDS
        return True

    def close_group(self):
        if self.pins is not None:
            try:
                self.pins.close()
            finally:
                self.pins = self.group = self.armed_at = None
        self.pulses = [self.neutral(i) for i in range(len(self.specs))]

    def targets(self):
        """The rows the selection drives: one thruster, or all four."""
        return range(len(self.specs)) if self.selected == 4 else (self.selected,)

    def command(self, pulse):
        """Set ``pulse(index)`` (clamped to that pin's range) on the selected thrusters; claims the group first."""
        if not self.open_group():
            return
        if self.arming_left() > 0:
            self.message = f'ESCs arming at neutral, {self.arming_left():.1f} s'
            return
        if not power_on(self.group) and self.group.power is not None:
            self.message = 'power is off: m turns it on'
            return
        pulses = list(self.pulses)
        for index in self.targets():
            p = self.specs[index].params
            pulses[index] = max(p['min'], min(p['max'], int(pulse(index))))
        self.group.write(pulses)
        self.pulses, self.message = pulses, ''

    def preset(self, effort):
        """±effort on each selected thruster through its pin's own effort curve, honouring its reversal."""
        def pulse(index):
            pin = self.specs[index]
            return pin.kind.effort(-effort if self.reversed[index] else effort, pin.params)
        self.command(pulse)

    def neutral_all(self):
        self.pulses = [self.neutral(i) for i in range(len(self.specs))]
        if self.group is not None:
            self.group.safe()

    def toggle_power(self):
        if self.group is None:
            if self.open_group():
                self.message = 'power on, ESCs arming at neutral'
            return
        if self.group.power is None:
            self.message = f'group {self.group.name} has no power pin'
            return
        self.neutral_all()
        on = not power_on(self.group)
        self.group.power.write(on)
        self.armed_at = self.clock() + ARMING_SECONDS if on else None
        self.message = f'power {"on" if on else "off"}'

    # Reversal.

    def toggle_reversed(self):
        if self.selected != 4:
            self.reversed[self.selected] = not self.reversed[self.selected]

    def save(self):
        if self.reversed == self.saved:
            self.message = 'nothing to save'
            return
        try:
            path = update_config({'reversed': list(self.reversed)})
        except (OSError, ValueError) as error:
            self.message = f'not saved: {error}'
            return
        self.saved = list(self.reversed)
        self.message = f'saved reversed to {path}; a restarted drive uses it'

    # Keys.

    def key(self, key):
        """Act on one key; False to quit."""
        if key in ('q', 'escape'):
            return False
        if key == 'up':
            self.selected = (self.selected - 1) % 5
        elif key == 'down':
            self.selected = (self.selected + 1) % 5
        elif key in ('left', 'right', '[', ']'):
            step = {'left': -10, 'right': 10, '[': -1, ']': 1}[key]
            self.command(lambda index: self.pulses[index] + step)
        elif key in ('f', 'b'):
            self.preset(PRESET if key == 'f' else -PRESET)
        elif key in ('z', 'x'):
            self.command(lambda index: self.specs[index].params['min' if key == 'z' else 'max'])
        elif key in ('0', 'space'):
            self.neutral_all()
        elif key == 'r':
            self.toggle_reversed()
        elif key == 's':
            self.save()
        elif key == 'm':
            self.toggle_power()
        return True

    # Drawing.

    def readback(self):
        """The pulse each pin reads back, or dashes while the group is not claimed."""
        if self.group is None:
            return ['-'] * len(self.specs)
        try:
            return ['-' if value is None else f'{value} µs' for value in self.group.read()]
        except OSError as error:
            return [f'? ({error.strerror or error})'] * len(self.specs)

    def header(self):
        left = self.arming_left()
        esc = ('closed (a pulse or m claims them)' if self.group is None else
               f'arming at neutral, {left:.1f} s' if left > 0 else
               'unpowered' if self.group.power is not None and not power_on(self.group) else 'armed')
        power = 'closed' if self.group is None else power_state(self.group)
        text = Text()
        text.append('thrusters', style=f'bold {ACCENT}')
        for label, value in (('power', power), ('ESCs', esc)):
            text.append(f'   {label} ', style='bold')
            text.append(value)
        text.append('\npins ', style='bold')
        text.append(str(self.pin_map.file or 'none'), style='dim')
        return text

    def table(self):
        """One row per thruster and ALL: the selected one marked (marker, bold, its name in the accent) with
        its editable cell in [brackets]; an unsaved reversal yellow; the bar centred on neutral, the effort
        right-aligned after it."""
        table = Table(box=None, padding=(0, 1, 0, 0), header_style='bold', pad_edge=False)
        for column in ('thruster', 'pin', 'at', 'label', 'rev', 'pulse', ' -100%   0   +100%', 'effort',
                       'readback'):
            table.add_column(column, justify='right' if column in ('pulse', 'effort') else 'left',
                             no_wrap=True)
        for index, (position, pin, readback) in enumerate(zip(POSITIONS, self.specs, self.readback())):
            chosen = self.selected == index
            pulse = self.pulses[index]
            effort = pulse_effort(pulse, pin)
            name = Text()
            name.append(f'{MARK} ' if chosen else '  ', style='bold')
            name.append(position.upper(), style=f'bold {ACCENT}' if chosen else None)
            rev = 'yes' if self.reversed[index] else ('no' if chosen else '-')
            table.add_row(
                name, pin.name, pin.at, Text(pin.label, style='dim'),
                Text(f'[{rev}]' if chosen else rev,
                     style='yellow' if self.reversed[index] != self.saved[index] else None),
                Text(f'{pulse} µs', style='bold' if chosen else None),
                Text(' ') + styled_bar(effort), Text(effort_text(effort), style='bold' if effort else 'dim'),
                Text(readback, style='dim'))
        name = Text()
        name.append(f'{MARK} ' if self.selected == 4 else '  ', style='bold')
        name.append('ALL', style=f'bold {ACCENT}' if self.selected == 4 else 'dim')
        table.add_row(name, '', '', '', '', '', '', '', '')
        return table

    def fields(self):
        """The selected row: ``FR selected:  thruster_fr at main/15  r reversed [no]``."""
        if self.selected == 4:
            return 'ALL selected: Drive keys move every thruster; select one to set its reversal'
        pin = self.specs[self.selected]
        return (f'{POSITIONS[self.selected].upper()} selected:  {pin.name} at {pin.at}  '
                f'r reversed [{"yes" if self.reversed[self.selected] else "no"}]')

    def footer(self):
        parts = [Text(self.fields(), style='bold')]
        if self.message:
            parts += [Text(''), Text(self.message, style='bold')]
        return Group(*parts, Text(''), *key_help())

    def render(self):
        return Group(self.header(), Text(''), self.table(), Text(''), self.footer())

    def close(self):
        self.close_group()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def run(args=None):
    from tether import pinmap
    from mhseals_hardware.keyboard import KeyReader
    for signum in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    try:
        screen = Screen()
    except (pinmap.Error, OSError, ValueError) as error:
        print(f'thrusters: {error}')
        return 1
    try:
        with KeyReader() as keys, Live(screen.render(), console=screen.console,
                                       refresh_per_second=REFRESH_HZ, auto_refresh=False) as live:
            while True:
                key = keys.read(timeout=1 / REFRESH_HZ)
                key = key.lower() if isinstance(key, str) and len(key) == 1 else key
                if key is not None and not screen.key(key):
                    break
                live.update(screen.render(), refresh=True)
    except KeyboardInterrupt:
        pass
    finally:
        screen.close()
        screen.console.print('Thrusters neutral, power off.')
    return 0
