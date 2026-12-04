# How the boat turns a command into thrust

The control stack is eight layers, **L0 to L7**, from the PWM pulse up to Nav2. Each layer has one
equation, one config key and one test or tool that sets it. The open-loop characterization (L3 to L5, and
the drift correction) is measured by **hydroid** (`astro hydroid ...`), a separate characterization tool:
it drives or watches the boat through this stack's own mux (never around RC, the stop or the e-stop), fits
the keys and writes an astro result that `astro apply` puts into the hardware YAML. This package keeps
all control: driver, mixer, mux and velocity controller.
(Not to be confused with crane's **sim tiers T0/T1/T2**: abstract, dynamic, Unity. Tiers are how detailed
a simulation is; layers are parts of the boat's control.)

## Example first

```console
$ astro mix 0.5 0 0      # surge 0.5; here with an example C and r = 0.8
L3 decoupling  part_k = C[:,k] * cmd_k  (C- column when cmd_k < 0)
  axis    cmd     column  part_k (surge, sway, yaw)
  surge  +0.500  C      +0.500  +0.020  -0.035
  sway   +0.000  C      +0.000  +0.000  +0.000
  yaw    +0.000  C      +0.000  +0.000  +0.000

L2 geometry mix  u_ik = M_i . part_k;  T_i = sum_k u_ik|u_ik| (x r when < 0)
L1 thruster law  e_i = sgn(T_i) sqrt|T_i| (/ r when < 0), r = 0.8
  thr   M row (surge sway yaw)     u_surge  u_sway   u_yaw      T_i     e_i
  FL  -1.000 +1.000 +1.000     -0.515  +0.000  +0.000   -0.212  -0.515
  FR  -1.000 -1.000 -1.000     -0.485  +0.000  +0.000   -0.188  -0.485
  RR  +1.000 -1.000 +1.000     +0.445  +0.000  +0.000   +0.198  +0.445
  RL  +1.000 +1.000 -1.000     +0.555  +0.000  +0.000   +0.308  +0.555
  desaturation: peak |e| 1.000 -> every e_i / 1.000

L0 PWM  reversed flips e; pulse = clip(1500 + 400 e, 1100, 1900) (the pin map's ESC defaults)
  thr   e_i     reversed  e_out   pulse
  FL   -0.515   False    -0.515    1294
  ...
FL, FR, RR, RL (us): 1294 1306 1678 1722
```

Read it top down:

1. **C (L3).** The surge column of C is `[1, 0.04, -0.07]`: the characterization found that pure surge
   also pushed the boat to port and turned it, so surge 0.5 also asks for sway +0.02 and yaw -0.035 to
   cancel that.
2. **M (L2).** FL's row is `[-1, +1, +1]`, so FL takes `-1·0.5 + 1·0.02 + 1·(-0.035) = -0.515`.
3. **e|e| (L1).** Thrust goes as `e|e|`, and reverse thrust is weaker by `r = 0.8`:
   `T = -0.515² · 0.8 = -0.212`. One axis alone gives back the same effort, `-0.515`. With several axes
   the thrusts add, and then `e = -sqrt(|T| / r)`.
4. **Desaturation (L2).** No `|e|` is over 1, so nothing is scaled.
5. **PWM (L0).** `1500 + 400 · (-0.515) = 1294 µs` on output 1.

`mix` prints L0 to L3 exactly as the driver computes them (both call `thruster_mixer.mix_stages`).

## The layers

The stack is a forward mix plus layered corrections, not an inverse allocation.

| Layer | Equation | Key | Test |
|---|---|---|---|
| L0 PWM | pulse = clip(1500 + 400·e, 1100, 1900) | fixed | – |
| L1 thruster law | thrust = e·\|e\|, × r when reversed | `reverse_thrust_ratio` | (bollard, later) |
| L2 geometry mix | u_ik = M_i·part_k; T_i = Σ_k u_ik\|u_ik\|; e = sgn·√\|T\|; uniform desaturation | `thruster_matrix`, `reversed` | `wiring` |
| L3 decoupling | part_k = C[:,k]·cmd_k (C⁻ when cmd_k < 0) | `decoupling`, `decoupling_negative` | hydroid |
| L4 speed curve | e\|e\| = d1·v + d2·v\|v\| per signed axis | `characterization.speed_curves` | hydroid |
| L5 response | τ = t95 / 3 (first order) | `characterization.t95`, `motion_limits` | hydroid |
| drift / trim | a constant effort that cancels the boat's own bias | `command_mux.auto_trim`, `characterization.mechanical_bias` | hydroid (`--auto-trim`) |
| L6 velocity loop | e = FF(L4⁻¹) + Kp·err + Ki·∫err, plus a drift observer | `controller.*` | `steps-surge`, `-sway`, `-yaw` (report only) |
| L7 Nav2 | MPPI limits from L4/L5, then critic weights | `characterization.nav2_limits` | `nav2`, then `trial` |

hydroid also judges the **conditions** (current and noise) and says how far its fit can be trusted.

### The ladder

Run it bottom up; each step assumes the layers below it are set.

```bash
astro down drive && astro wiring       # L2, once per wiring change, boat tied up; then astro up drive
astro hydroid check                    # the vehicle folder ($HYDROID_VEHICLE, from the profile) and its topics
astro hydroid run standard             # L3 + L4/L5 + trim, automated (astro hydroid drive: by hand, keyboard)
astro hydroid export astro CARD --current ~/.config/mhseals/hardware.yaml --auto-trim
astro apply RESULT                     # the file the export printed
astro down drive && astro up drive --with controller
astro test steps                       # L6: rise, overshoot, settling, steady-state error
astro test nav2 && astro apply nav2    # L7 limits; restart navigation, then astro trial
```

`astro test status` shows what is applied, measured, stale or pending, and the next step. A result goes
stale when a key below it changes (for example, a new C makes the steps stale). `astro hydroid --help`
lists hydroid's own commands (`verify` checks a straight run after an apply).

## Each layer

### L0 PWM

- **Equation:** pulse = clip(1500 + 400·e, 1100, 1900) µs at 50 Hz; 1500 is stop.
- **Key / test:** none. Effort e is normalised to [-1, 1]; nothing here is tuned.

### L1 Thruster law

- **Equation:** T = e|e|; below zero, T × r.
- **Key:** `reverse_thrust_ratio` r, in [0.5, 1].
- **Test:** none yet. Keep `r = 1` until a bollard test measures it. A direction-dependent effect on one
  axis belongs in C⁻ instead. A `reversed` thruster has its weak side at positive effort.

### L2 Geometry mix

- **Equation:** for each axis k, thruster i alone would take `u_ik = M_i · part_k`. The thrusts add,
  `T_i = Σ_k u_ik|u_ik|` (× r below zero), and each thruster takes the effort that gives `T_i`. Adding
  thrust rather than effort keeps a diagonal straight. When any `|e|` is over 1, all four are divided by
  the largest, so the direction is kept and only the magnitude is lost.
- **Keys:** `thruster_matrix` M (rows FL, FR, RR, RL; columns surge, sway, yaw), then `reversed` (a
  thruster wired or mounted backwards). Which pin drives each thruster is the pin map's thruster group, in
  FL, FR, RR, RL order (`astro tether`).
- **Test:** `astro wiring` (stop `drive` first, boat tied up): pulses each thruster pin and asks what moved.

```text
FL  -1  +1  +1
FR  -1  -1  -1
RR  +1  -1  +1
RL  +1  +1  -1
```

### L3 Decoupling

- **Equation:** part_k = C[:,k]·cmd_k. Each commanded axis takes its column of C, so "surge only" becomes
  the mix that actually moves the boat in surge only. C is 3×3, identity means no correction, entries
  within ±2, diagonal positive.
- **Keys:** `decoupling` (C) and `decoupling_negative` (C⁻, the column used when an axis is commanded
  below zero; `null` means same as C). Both change live.
- **Measured by:** hydroid, composed with the matrices the data were taken through (`--current`).
  `astro apply` writes C and C⁻ and sets them on the driver:

```bash
ros2 param set /thruster_pwm_node decoupling "[1.0, 0.0, 0.0, 0.04, 1.0, 0.0, -0.07, 0.0, 1.0]"
```

### L4 Speed curve

- **Equation:** for each signed axis (`surge+`, `surge-`, … `yaw-`), the effort that holds a steady
  speed v is `e|e| = d1·v + d2·v|v|` (linear plus quadratic drag, in thrust units).
- **Key:** `characterization.speed_curves.<axis><sign>: {d1, d2}`, d1 ≥ 0.
- **Measured by:** hydroid (non-negative fit of d1, d2 per signed axis). The velocity controller's
  feed-forward is this curve inverted.

### L5 Response

- **Equation:** t95 is the rise time to 95 %; a first-order model has τ = t95 / 3.
- **Keys:** `characterization.t95` and `characterization.motion_limits` (`velocity`, `acceleration`,
  `deceleration`, each `{surge, sway, yaw}`).
- **Measured by:** hydroid, in the same result. The controller clips its target to `motion_limits.velocity`
  and refuses to start without it. They apply after a restart of `drive --with controller`.

### Drift and trim

- **Keys:** `command_mux.auto_trim` (surge, sway, yaw effort the mux adds to the auto lane only; live) and
  `characterization.mechanical_bias` (the body velocity the bias causes, for the controller's feed-forward).
- **Measured by:** hydroid. With `--auto-trim` its export writes the trim into `command_mux.auto_trim` and
  sets `mechanical_bias` to zero, so the bias is cancelled once, physically; without it, only
  `mechanical_bias`.

### L6 Velocity loop

- **Equation:** `e = FF(target − bias − drift_body) + Kp·err + Ki·∫err`, clipped to [-1, 1]. FF is the
  L4 curve inverted; the integral stops on an axis pinned at ±1; the drift observer learns current and
  wind in the world frame while the boat holds still and rotates them into the body every cycle.
- **Keys:** `controller.kp`, `ki`, `integral_limit`, `drift_time_constant`, `drift_command_limit`,
  `drift_limit`, `drift_carry`, `proximity_distance`, `obstacle_timeout`, `odom_timeout`. The gains change
  live: `ros2 param set /calibrated_velocity_controller kp "[0.8, 0.8, 0.6]"`.
- **Test:** `steps-<axis>` (needs `drive --with controller`) steps to half the velocity limit and reports
  rise, overshoot, settling and steady-state error. It changes nothing: tune the gains live and rerun.

`calibrated_velocity_controller` turns Nav2's body velocity on `topics.auto` (`/cmd_vel`) into effort on
`topics.effort`, and drives only while the mux input is `auto` (otherwise it resets). Between L6 and L3
sits `command_mux`: duplicate > RC > chosen stop > manual > auto (ramped in from zero, plus `auto_trim`) > idle
([authority.md](authority.md)). Drift that changes with heading is not in C; L6 estimates it online.

### L7 Nav2

- **Equation:** MPPI's velocity cap is the smaller of what the boat showed (L5) and what its lag allows
  (stop within 1 m, ramps of 3 lags, a turn overshooting at most half the yaw tolerance); once a
  `steps-<axis>` run held a step settled both ways, `velocity_margin` (0.5) of that step, within the same
  lag caps on the step's closed-loop lag. Its
  acceleration cap is `accel_margin` (0.5) of what the boat can do: the smallest of the L5 acceleration,
  the deceleration when measured, and the slope of the largest `steps-<axis>` steps (L6).
- **Key:** `characterization.nav2_limits: {velocity: [vx, vy, wz], acceleration: [ax, ay, az]}`.
  mhseals_nav reads it at launch through this package's loader.
- **Test:** `nav2` needs no motion. Apply it and restart navigation. Critic weights are tuned after, with
  `astro trial` ([mhseals_nav: Tuning Nav2](https://github.com/MHSeals/mhseals_nav#tuning-nav2)).

## Where the values live

One state file holds everything measured and tuned (`~/.config/mhseals/hardware.yaml`), loaded over
`config/default.yaml` and the profile's wiring; only `astro apply` writes it. The layering and the live keys
are in the [README: Configuration](../README.md#configuration).
