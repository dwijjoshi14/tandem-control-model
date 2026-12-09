# Results

Every number here is produced by this repository on the date and commit stated.
Nothing has been measured on hardware.

## Day 1, 2026-12-08

### Open loop agreement with the twin

`data/twin_open_loop.csv` is 20 ms of TANDEM-SIM's `IdealPlant` driven with three
fixed duty ratios: 0 to 10 ms on the beta axis, 10 to 15 ms with the bridge at
50 percent on all three legs, 15 to 20 ms reversed. No controller is involved at
either end.

| Item | Value |
| --- | --- |
| Samples compared | 80, one every 250 us |
| Peak phase current | 6.629 A |
| Peak speed | 163.85 rad/s |
| Phase A current, rms error | 8.8e-06 A |
| Phase A current, peak error | 4.9e-05 A |
| Speed, peak error | 8.8e-04 rad/s |
| Angle, peak error | 9.1e-07 rad |

The peak current error is 7 parts per million of the peak current. The fixture
prints duties to three decimals while the twin holds them as single precision
floats, so a duty of 0.450 is 0.449999988 inside the twin; that alone accounts
for the residual. It is not a difference in the physics, and the test bar of
1.5e-04 A is set where a real model difference would fail.

### Identities, checked against the datasheet

| Item | Computed | Datasheet | Difference |
| --- | --- | --- | --- |
| Torque constant, 1.5 p lambda | 0.046095 N m/A | 0.0461 N m/A | 0.011 percent |
| Mechanical time constant, J R_pp / Kt^2 | 0.630 ms | 0.632 ms | 0.3 percent |
| Electrical time constant, L / R | 0.880 ms | 0.88 ms (derived in the source table) | 0.05 percent |

The 0.011 percent on the torque constant is the flux linkage rounded to three
figures in the source parameter table, not a different motor.

### What day 1 does not show

- It does not show either model is correct. Two implementations of the same
  equations agreeing is a regression guard, not a validation.
- There is no block diagram yet. Scilab cannot be installed where this was
  built, so day 2 starts with the toolchain, not with the diagram.
- No controller, no delay, no bilateral pair, no hardware in the loop.
- The dataset is a simulation of a simulation. Nothing here is a measurement.

## Day 2, 2026-12-09

### The same motor in the rotor frame

`model/dq_plant.py` integrates d and q current instead of three phase currents.
`tools/replay_dq.py` feeds it the same fixture, one duty vector per control
window, and compares it with the twin and with the phase plant.

| Item | Value |
| --- | --- |
| Samples compared | 80, one every 250 us |
| Phase A current, rms error against the twin | 1.97e-03 A |
| Phase A current, peak error against the twin | 7.54e-03 A |
| Phase B current, peak error | 6.13e-03 A |
| Speed, peak error | 1.57e-01 rad/s |
| Angle, peak error | 1.83e-04 rad |

The peak current error is 0.11 percent of the 6.6 A peak, which is wider than
the phase plant's 7 parts per million. The reason is not the physics. The dq
plant holds the rotor frame still for one 1 us step and the phase plant lets the
rotor turn; at 163.85 rad/s and 7 pole pairs the frame turns 1.1e-3 rad in one
step. That is a discretisation, so it must shrink with the step. It does, at the
same 4 to 1 rate:

| Plant step | dq against phase plant, phase A peak, first 40 rows |
| --- | --- |
| 1 us | 3.014e-03 A |
| 250 ns | 7.530e-04 A |
| 62.5 ns | 1.882e-04 A |

The test suite fails if that ratio is worse than 3 to 1. A model difference
would not shrink at all.

### The controller blocks

Gains are computed from the parameter set, in `CascadeGains.from_design`.

| Loop | Rate | Gains |
| --- | --- | --- |
| position | 1 kHz | 98.17 1/s |
| velocity | 2 kHz | 0.01254 A/(rad/s), 0.05452 A/rad |
| current d and q | 20 kHz | 2.4127 V/A, 2742.6 V/(A s) |
| limits | | 6 A, 20.78 V (bus / sqrt 3) |

The current gains cancel the winding pole and leave an open loop of `wc/s` at
1.5 kHz. The velocity gains cancel the mechanical pole at 40 Hz. The position
gain is `wv / (4 zeta^2)` with zeta 0.8.

A 0.2 rad position step, 0.6 s of simulated time:

| Item | Value |
| --- | --- |
| Final position | 0.199997 rad, error 2.75e-06 rad |
| Overshoot | 4.47 percent |
| Settled to 2 percent | 41.2 ms |
| Peak q axis current | 0.2323 A |
| Peak d axis current | 3.2e-04 A |
| Peak voltage | 0.629 V of 20.78 V |

### The loop code against the fixture

With the controller bypassed, `CascadeLoop.run` applies the probe's three duty
vectors at the probe's times and logs at the same 250 us. Over the 80 samples
the worst phase A current error against the twin is 7.54e-03 A, the same value
the dq plant alone gives. The frame conversions and the three rate split did not
move the plant, which is what this check is for.

### What day 2 does not show

- The step is 0.2 rad and the bridge peaks at 0.63 V, so the voltage limiter and
  the current limiter are never reached in the closed loop test. They are tested
  by forcing smaller limits, not by a manoeuvre that needs them.
- No transport delay, no back EMF feed forward, no current sensor noise, no
  quantisation, no filter in the loop.
- The cascade is not checked against the twin's own controller gains. Day 4
  does that; until then these are gains chosen by design formula.
- There is no Xcos diagram. Scilab installs and runs headless, but this build
  has no diagram editor and cannot read or write a `.zcos` file. See
  `docs/toolchain.md` for the evidence and for what day 3 needs.
- Nothing here is measured on hardware. A 0.2 rad step in a model is not a
  haptic result, and no part of this repository has touched a motor.
