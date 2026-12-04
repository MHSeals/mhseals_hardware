# mhseals_hardware

### Overview

Drives the boat's four thrusters from ROS 2. A command mux picks who drives, and a mixer turns the command into four
pulses on the ODROID-M2's hardware PWM. In the simulator the same pulses go out on a topic. How a command becomes
thrust, layer by layer: [docs/CONTROL.md](docs/CONTROL.md).

### Usage

```bash
astro up drive                      # driver + mux on the boat computer, after localization
astro up drive --with controller    # ... plus the velocity controller (needs a characterization: astro hydroid)
astro mix 0.5 0 0                   # what surge 0.5 becomes, stage by stage
astro thrusters                     # drive each thruster, set reversed
astro estop                         # cut ESC power now; astro estop clear powers it again
```

`drive.launch.py` is the only way the stack starts (mhseals_nav's `drive` layer). It runs `thruster_pwm_node` (mixer and PWM), `command_mux`
(rc > stop > manual > auto) and, with `controller:=true`, `calibrated_velocity_controller`. Losing an input sends
neutral after 0.5 s and nothing stays locked. Only the RC stop switch and `astro estop` latch, and
`astro estop clear` releases them. Secure the boat and clear the propellers before driving thrusters.

### Hardware

The thruster pins are the vessel profile's pin map (`pins.yaml`): the `group` named in the config lists the ESC pins
in FL, FR, RR, RL order plus the power switch. `astro tether` shows and moves them; `astro thrusters wiring` fixes the
order. Run `scripts/install_odroid_access.sh` once per ODROID, on the host, so the container can reach the pins.

### Configuration

Each layer is loaded over the one before it: `config/default.yaml` (documented in `config/schema.yaml`), the vessel
profile's `thrusters:` section, then `~/.config/mhseals/hardware.yaml`, which `astro apply` writes. The loader
refuses unknown keys and names `file:line`.

### Development

```bash
python3 -m pytest -q        # pure Python, no ROS, a few seconds
```
