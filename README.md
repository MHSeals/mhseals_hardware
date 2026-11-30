# mhseals_hardware

### Overview

Drives the boat's four thrusters from ROS 2. A command mux picks who drives, and a mixer turns the command into four
pulses on the ODROID-M2's hardware PWM. In the simulator the same pulses go out on a topic. How a command becomes
thrust, layer by layer: [docs/CONTROL.md](docs/CONTROL.md).

### Usage

```bash
astro up drive                      # driver + mux on the boat computer (drive.launch.py)
astro up drive --with controller    # ... plus the velocity controller (needs a characterization)
astro mix 0.5 0 0                   # what surge 0.5 becomes, stage by stage
astro thrusters                     # drive each output, set wiring and pins
astro estop                         # cut ESC power now; astro estop clear powers it again
```

`drive.launch.py` is the only way the stack starts. It runs `thruster_pwm_node` (mixer and PWM), `command_mux`
(rc > stop > manual > auto) and, with `controller:=true`, `calibrated_velocity_controller`. Losing an input sends
neutral after 0.5 s and nothing stays locked. Only the RC stop switch and `astro estop` latch, and
`astro estop clear` releases them. Secure the boat and clear the propellers before driving thrusters.

### Hardware

| Output | J2 pin | PWM |
| --- | --- | --- |
| 1 | 7  | PWM7  |
| 2 | 12 | PWM3  |
| 3 | 15 | PWM15 |
| 4 | 33 | PWM8  |
| MOSFET enable | 13 | `mosfet_chip`, `mosfet_line` |
| Signal ground | 6 | |

`channel_map` decides which thruster each output drives. Run `scripts/install_odroid_access.sh` once per ODROID, on
the host, so the container can reach the PWM channels.

### Configuration

Each layer is loaded over the one before it: `config/default.yaml` (documented in `config/schema.yaml`), the vessel
profile's `thrusters:` section, then `~/.config/mhseals/hardware.yaml`, which `astro apply` writes. The loader
refuses unknown keys and names `file:line`.

### Development

```bash
python3 -m pytest -q        # pure Python, no ROS, a few seconds
```
