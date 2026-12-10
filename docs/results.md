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
- There is no Xcos diagram on this day. Day 3 adds one; see below.
- Nothing here is measured on hardware. A 0.2 rad step in a model is not a
  haptic result, and no part of this repository has touched a motor.

## Day 3, 2026-12-10

### The diagram

`xcos/build_tandem_joint.sce` builds the same model in Xcos blocks and runs it
with the Xcos solver. Nothing was drawn by hand and no display was involved.

| Item | Value |
| --- | --- |
| Blocks | 42 |
| Links | 56 |
| Clocks | 1 kHz position, 2 kHz velocity, 20 kHz current, 200 Hz log |
| Plant | continuous dq, run at the solver's 1 us maximum step |
| Logged | position, speed, q current, q voltage, one row per 5 ms |
| Wall clock | 1.2 s for 0.6 s of simulated time |

The three loops are `DLR` blocks, which hold a discrete transfer function and
are clocked. The current loop is written as the exact z form of the Python block,
`H(z) = ((kp + ki dt) z - kp) / (z - 1)`, so the two recursions are the same
equation and not two tunings of it. The plant is the same four state equations as
`model/dq_plant.py`, built from `INTEGRAL_f`, `GAINBLK_f`, `SUMMATION` and
`PRODUCT` blocks, with the cross coupling and the back EMF as explicit terms.

### The step, both tools

0.2 rad reference, 0.6 s, both traces sampled on the same 5 ms grid.

| Metric | Xcos | Python | Gap |
| --- | --- | --- | --- |
| Final position | 0.199997 rad | 0.199997 rad | 4.24e-08 rad |
| Overshoot | 4.4569 percent | 4.4546 percent | 2.24e-03 percent |
| Settled to 2 percent | 40.0 ms | 40.0 ms | under one grid step |
| Peak q current on this grid | 0.055686 A | 0.055682 A | 4.23e-06 A |
| Peak q voltage | 0.629158 V | 0.629224 V | 6.68e-05 V |

Worst sample by sample difference over the 120 shared rows:

| Channel | Worst difference | Of what |
| --- | --- | --- |
| Position | 9.07e-06 rad | 4.5e-05 of the 0.2 rad step |
| Speed | 1.26e-03 rad/s | 9.5e-05 of the 13.2 rad/s peak |
| q axis current | 4.85e-06 A | 2.1e-05 of the 0.2323 A spike |
| q axis voltage | 6.68e-05 V | 1.1e-04 of the 0.63 V peak |

The gap that remains is the solver: the Xcos plant is integrated adaptively with
a 1 us ceiling, the Python plant takes a fixed 1 us Euler step. Two different
integrators on the same equations cannot land on the same bits, and the test
bars sit at roughly twice these numbers.

### The peak current depends on the log grid

Day 2 reported a peak q current of 0.2323 A. That run logged every 0.2 ms. The
same run peaks at 0.1926 A on a 1 ms grid, 0.1414 A on a 2 ms grid and 0.0557 A
on the 5 ms grid above, because the current spikes for a few milliseconds and a
sampler cannot see what it skips. All of those numbers are of one curve. That is
why the comparison puts both traces on one grid first: two traces, two grids and
one difference would be a measurement of the grids, not of the model.

### What day 3 does not show

- No current limit, no vector voltage limit and no anti wind up in the diagram.
  None of the three acts in this step: 0.63 V of 20.78 V and 0.19 A of 6 A. The
  Python tests cover them by forcing smaller limits, and the diagram does not.
- No delay, no back EMF feed forward, no sensor noise, no quantisation. Day 4.
- The diagram file is `xcos/tandem_joint.sod`, the HDF5 container Scilab 6
  writes. It is not a `.zcos` zip, because this build has no Java editor to write
  one. It is 1.2 MB of graphics and model data, so it is not committed; the
  script writes it in a second. `load` and `scicos_simulate` read and run it
  here; a machine with a display has not opened it.
- Nothing here is measured on hardware.
