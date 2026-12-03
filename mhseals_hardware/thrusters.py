"""thrusters: the thruster bench tools.

    thrusters [test|config]          the thrusters screen: drive each thruster of the pin map's group
    thrusters wiring [--manual]      pulse each pin in turn and say what moved; fixes the pin map, saves reversed
"""

import sys

SUBCOMMANDS = ('test', 'config', 'wiring')
# Gone to tether: what to type instead.
MOVED = {'mosfet': 'astro tether test thruster_power on', 'free': 'astro tether free'}


def main(args=None):
    args = sys.argv[1:] if args is None else list(args)
    sub, rest = (args[0], args[1:]) if args else (None, [])
    if sub in (None, 'test', 'config'):
        if not sys.stdin.isatty():
            print(__doc__.rstrip())
            return 0 if sub is None else 1
        from mhseals_hardware.thruster_screen import run
        return run(rest)
    if sub == 'wiring':
        from mhseals_hardware.identification import main as wiring
        return wiring(rest)
    if sub in MOVED:
        print(f'thrusters {sub} is gone: use {MOVED[sub]}', file=sys.stderr)
        return 2
    print(__doc__.rstrip(), file=sys.stdout if sub in ('-h', '--help') else sys.stderr)
    return 0 if sub in ('-h', '--help') else 2


if __name__ == '__main__':
    sys.exit(main())
