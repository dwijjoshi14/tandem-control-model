# Results

Every number here is produced by this repository on the date and commit stated.
Results come from the model.

## Stage 1, 2026-12-08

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

### What stage 1 does not show

- It does not show either model is correct. Two implementations of the same
  equations agreeing is a regression guard, not a validation.
- There is no block diagram yet. Scilab cannot be installed where this was
  built, so stage 2 starts with the toolchain, not with the diagram.
- Plant only in this check: controller, delay and bilateral pair are added in the closed loop runs.
- The dataset is a simulation of a simulation. Nothing here is a measurement.


## Stage 2, 2026-12-09

### The same motor in the rotor frame

`model/dq_plant.py` integrates d and q current instead of three phase currents.
`tools/replay_dq.py` feeds it the same fixture, one duty vector per control
window, and compares it with the twin and with the phase plant.

| Item | Value |
| --- | --- |
| Samples compared | 80, one every 250 us |
| Phase A current, rms error against the twin | 1.97e-03 A |
| Phase A current, peak error against the twin | 7.54e-03 A |
| Phase B, peak error | 6.13e-03 A |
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

### What stage 2 does not show

- The step is 0.2 rad and the bridge peaks at 0.63 V, so the voltage limiter and
  the current limiter are never reached in the closed loop test. They are tested
  by forcing smaller limits, not by a manoeuvre that needs them.
- No transport delay, no back EMF feed forward, no current sensor noise, no
  quantisation, no filter in the loop.
- The cascade is not checked against the twin's own controller gains. Stage 4
  does that; until then these are gains chosen by design formula.
- There is no Xcos diagram on this day. Stage 3 adds one; see below.
- Results come from the model. A 0.2 rad step in a model is not a
  haptic result from the model.

## Stage 3, 2026-12-10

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

Stage 2 reported a peak q current of 0.2323 A. That run logged every 0.2 ms. The
same run peaks at 0.1926 A on a 1 ms grid, 0.1414 A on a 2 ms grid and 0.0557 A
on the 5 ms grid above, because the current spikes for a few milliseconds and a
sampler cannot see what it skips. All of those numbers are of one curve. That is
why the comparison puts both traces on one grid first: two traces, two grids and
one difference would be a measurement of the grids, not of the model.

### What stage 3 does not show

- No current limit, no vector voltage limit and no anti wind up in the diagram.
  None of the three acts in this step: 0.63 V of 20.78 V and 0.19 A of 6 A. The
  Python tests cover them by forcing smaller limits, and the diagram does not.
- No delay, no back EMF feed forward, no sensor noise, no quantisation. Stage 4.
- The diagram file is `xcos/tandem_joint.sod`, the HDF5 container Scilab 6
  writes. It is not a `.zcos` zip, because this build has no Java editor to write
  one. It is 1.2 MB of graphics and model data, so it is not committed; the
  script writes it in a second. `load` and `scicos_simulate` read and run it
  here; a machine with a display has not opened it.
- Results come from the model.


## Stage 4, 2026-12-11

### What the loop gained, and what each part is worth

The twin timestamps its own control chain in `docs/spec.md`: the duty from the
previous tick applies at the window start, the converter latches current at the
window centre and the firmware tick runs at the window end. A sample is acted on
25 to 75 us later, mean 50 us, one switching period. Stage 4 puts that in the loop
as one control window of delay on the commanded dq voltage, and adds the three
feed forward terms `-we L iq`, `+we L id` and `+we lambda` that the firmware adds
for the same reason.

Each change is run on its own against the same plant and the same 0.2 rad step,
so neither is credited with the other's effect:

| Variant | Overshoot | Settled to 2 pct | Final error | Peak iq | Peak v |
| --- | --- | --- | --- | --- | --- |
| stage 2 loop, no delay, no feed forward | 4.47 percent | 41.2 ms | 2.75e-06 rad | 0.2323 A | 0.629 V |
| delay only, 50 us | 4.47 percent | 41.2 ms | 2.75e-06 rad | 0.2972 A | 0.411 V |
| feed forward only | 1.83 percent | 22.2 ms | 1.98e-08 rad | 0.2438 A | 0.629 V |
| delay and feed forward | 1.82 percent | 22.2 ms | 2.04e-08 rad | 0.2975 A | 0.437 V |
| twin gains, delay and feed forward | no overshoot above the reference | 25.2 ms | 7.75e-14 rad | 1.0245 A | 0.925 V |

The delay on its own moves almost nothing at this crossover, which is the point
of measuring it before believing it: 50 us is 0.013 rad of phase at the 40 Hz
velocity crossover and it does not reach the position loop. What it does change
is the peak q current, 0.2323 to 0.2972 A, because the bridge holds zero for the
first window and the current has to catch up in the second.

The feed forward is worth more than the delay costs. It removes the back EMF
term from the q axis error and the coupling term from the d axis, so the PI no
longer spends its transient fighting the rotor's own voltage: overshoot falls
from 4.47 to 1.82 percent and settling from 41.2 to 22.2 ms. The d axis peak
current falls from 3.3e-04 to 1.4e-04 A with both blocks in. That is not a tuned
loop beating an untuned one; the same gains run in both rows.

### The twin's own gains

`CascadeGains.from_twin` runs the twin's commissioned gains unchanged: current
1.61 V/A and 1830 V/(A s), speed 0.0313 A/(rad/s) and 2.95 A/rad, position
157 1/s. The firmware scales the speed gains by an inertia ratio and a crossover
ratio, and both are exactly 1.0 for a bare rotor, so nothing is adjusted here.

| Item | Design gains | Twin gains |
| --- | --- | --- |
| Current crossover | 1.5 kHz | 1.0 kHz |
| Speed crossover | 40 Hz | 100 Hz |
| Position gain | 98.17 1/s | 157 1/s |
| Overshoot above the reference | 1.82 percent | none on this grid |
| Settled to 2 percent | 22.2 ms | 25.2 ms |
| Peak q current | 0.2975 A | 1.0245 A |
| Peak d current | 1.4e-04 A | 2.0e-03 A |
| Peak voltage | 0.437 V | 0.925 V |

The twin's loop is stiffer and four times the current for no faster a step. That
is the honest comparison: a faster inner loop buys disturbance rejection and
costs current, and at 1.0 A of the 6 A limit neither is near a constraint here.
The limits are this model's, 6 A and `bus / sqrt(3)`. The twin's own are wider,
2.74 A on the speed output and 95 percent of `bus / sqrt(3)`, and copying them
too would have made the comparison change two things at once.

### The delay margin

The delay is a design parameter here, so it can be swept. Whole control windows,
design gains, feed forward on:

| Windows | Delay | Overshoot | Settles to 2 pct | Peak iq | Peak v |
| --- | --- | --- | --- | --- | --- |
| 0 | 0 us | 1.83 percent | 22.2 ms | 0.2438 A | 0.629 V |
| 1 | 50 us | 1.82 percent | 22.2 ms | 0.2975 A | 0.437 V |
| 2 | 100 us | 1.81 percent | 22.2 ms | 0.3532 A | 0.697 V |
| 3 | 150 us | 70.04 percent | never | 9.4799 A | 20.785 V |
| 4 | 200 us | 49.05 percent | never | 11.8177 A | 20.785 V |
| 8 | 400 us | 313.34 percent | never | 22.9152 A | 20.785 V |
| 16 | 800 us | 266.59 percent | never | 42.3475 A | 20.785 V |

The loop holds to 2 windows and does not settle at 3. Between 100 and 150 us of
delay this cascade goes from a 22 ms step to a limit cycle that sits on the
voltage circle, and the peak current grows with the delay after that because the
voltage stays clipped. The twin's own chain is 50 us, so it has one window of
margin in hand, not two.

That margin is a property of these gains, not of the plant. The current loop is
the one that turns first: at 1.5 kHz crossover, 150 us is 1.41 rad of phase, 81
of the 90 degrees the plant already takes there, and the voltage limit is what
the failure then leans on. This paragraph first printed 0.14 rad. Stage 5 checked
the arithmetic and corrected it; the conclusion held, and
`tools/delay_margin.py` now prints the table it came from.

### The diagram, rebuilt with both blocks

`xcos/build_tandem_joint.sce` now builds 50 blocks and 69 links: the delay is a
`DLR` holding `H(z) = 1/z` clocked at 20 kHz, and the feed forward is a gain of
-1 on `L we iq`, a sum of `L we id` and `lambda we`, and two summing blocks
between the PI outputs and the plant.

| Metric | Xcos | Python | Gap |
| --- | --- | --- | --- |
| Final position | 0.200000 rad | 0.200000 rad | 2.32e-08 rad |
| Overshoot | 1.7894 percent | 1.7882 percent | 1.23e-03 percent |
| Settled to 2 percent | 20.0 ms | 20.0 ms | under one grid step |
| Peak q current on this grid | 0.051367 A | 0.051360 A | 6.77e-06 A |
| Peak q voltage | 0.428583 V | 0.428536 V | 4.72e-05 V |

Worst sample by sample difference over the 120 shared rows: 1.01e-05 rad of
position, 1.59e-03 rad/s of speed, 8.74e-06 A of q current, 4.72e-05 V of q
voltage. The bars in `tests/test_xcos.py` sit where a real difference between the
two models would fail, not where these numbers landed.

### What stage 4 does not show

- The feed forward uses the true speed at the 20 kHz tick. The twin has a 2 kHz
  velocity estimate and uses that, so its feed forward is up to 0.5 ms stale and
  the model's is not. Both the Python loop and the diagram do the same thing, so
  they agree with each other and both are optimistic about what the firmware can
  know. The twin's own results put the cost of that at the load dip.
- The delay is one whole window. The twin's chain is 25 to 75 us depending on
  where in the window the sample lands, and a constant 50 us is the mean of that
  spread, not its worst case. The sweep gives the trend at 50 us steps, not a
  timing analysis.
- No jitter, no sampling noise, no encoder quantisation, no dead time, no bus
  ripple. The twin has all five by stage 3 and this model has none of them, so its
  limit cycle at 150 us starts later than it would with them in.
- The twin's gains are run without the 10 ms speed command filter, because the
  filter is on a speed step and this is a position step; the twin's own stage 4
  records the position loop as P into the 2 kHz PI with no reference filter, so
  that is the same structure.
- The current clamp is on the reference, not on the phase current. With a 0.05 A
  clamp the measured peak is 0.0603 A, 20.6 percent over, during the first
  hundreds of microseconds of the transient.
- The diagram still has no current limit, no voltage circle and no anti wind up,
  and it does not take the feed forward out of the PI's budget the way
  `model/control.py` does. None of that acts in this step.
- Results come from the model. A 0.2 rad step in a model, with a delay
  taken from a document about a simulation and not from a measurement of a
  converter, is a prediction about a model.

## Stage 5, 2026-12-12

### The stage 4 note, checked

Stage 4 ended with one sentence that had not been tested: the current loop is the
one that turns at 3 windows of delay. It also had a number that was wrong. It put
the delay's phase lag at 150 us and 1.5 kHz at 0.14 rad, which is ten times too
small; the true value is 1.41 rad, 81 degrees. The conclusion happened to hold,
but only the arithmetic below shows that it does.

A loop built as `wc/s` has 90 degrees of phase at its crossover, so what the
delay adds comes straight off the margin:

| Loop | Crossover | 1 window | 2 windows | 3 windows |
| --- | --- | --- | --- | --- |
| current, design | 1.5 kHz | 27.0 deg lag, 63 left | 54.0 deg, 36 left | 81.0 deg, 9 left |
| current, twin | 1.0 kHz | 18.0 deg lag, 72 left | 36.0 deg, 54 left | 54.0 deg, 36 left |
| velocity, design | 40 Hz | 0.7 deg lag | 1.4 deg | 2.2 deg |
| position, design | 15.6 Hz | 0.3 deg lag | 0.6 deg | 0.8 deg |

At 3 windows the two outer loops have lost less than 3 degrees. The current loop
has lost 81 of the 90 it had, and the twin's current loop, half the bandwidth,
has lost 54. That is arithmetic on the design, not a measurement of the loop, so
the next two tables check it.

### The same 150 us, one gain changed

`tools/delay_margin.py`, design gains, 150 us of delay, the speed and position
gains held at their design values and only the current crossover moved:

| Current crossover | kp V/A | ki V/(A s) | Overshoot | Settled to 2 pct | Peak iq | Peak v |
| --- | --- | --- | --- | --- | --- | --- |
| 300 Hz | 0.4825 | 548.5 | 1.48 percent | 21.4 ms | 0.207 A | 0.465 V |
| 600 Hz | 0.9651 | 1097.0 | 1.69 percent | 22.0 ms | 0.272 A | 0.448 V |
| 900 Hz | 1.4476 | 1645.6 | 1.76 percent | 22.2 ms | 0.329 A | 0.453 V |
| 1200 Hz | 1.9302 | 2194.1 | 1.79 percent | 22.2 ms | 0.429 A | 0.533 V |
| 1500 Hz | 2.4127 | 2742.6 | 70.04 percent | never | 9.480 A | 20.785 V |
| 1800 Hz | 2.8953 | 3291.1 | 27.54 percent | never | 9.544 A | 20.785 V |

One number changed between rows and it decided the step. The knee sits between
1.2 and 1.5 kHz, which is where the delay takes the margin from 25 degrees to 9.
So the current loop is the one that fails, and the stage 4 sentence is right even
though its arithmetic was not.

### What the failure looks like

The gain set matters as much as the plant: the twin's own gains hold where the
design ones do not.

| Gains | Windows | Overshoot | Settled | Peak iq | Peak v | Residue |
| --- | --- | --- | --- | --- | --- | --- |
| design | 2 | 1.81 percent | 22.2 ms | 0.353 A | 0.697 V | none |
| design | 3 | 70.04 percent | never | 9.480 A | 20.785 V | 35.6 Hz, irregular |
| design | 4 | 49.05 percent | never | 11.818 A | 20.785 V | 51.1 Hz, irregular |
| design | 5 | 31.58 percent | never | 15.482 A | 20.785 V | 196.8 Hz, irregular |
| twin | 2 | none above reference | 25.2 ms | 1.300 A | 1.939 V | none |
| twin | 3 | none above reference | 25.2 ms | 1.514 A | 1.845 V | none |
| twin | 4 | none above reference | 25.2 ms | 1.875 A | 2.128 V | none |
| twin | 5 | 53.92 percent | never | 14.544 A | 20.785 V | 155.6 Hz, irregular |

The residue is counted from zero crossings over the last 450 ms of the run. It
is not the 1.5 kHz crossover and it is not stable from one window count to the
next, because the voltage is on its limit for most of the cycle. This is a
clipped limit cycle, not the inner loop ringing at its own frequency. Its onset
is set by the current loop's phase margin, which is what the sweep above shows.

One measurement rule came out of this table. The swept runs first counted a step
as settled whenever the last sample outside the 2 percent band was before the end
of the run, so a limit cycle that crossed the band on its final sample passed:
the twin at 6 windows was reported as settled at 599.4 ms. All three tools now
require the loop to stay inside the band for the last 100 ms. The numbers above
are under that rule.

### The diagram on the twin's gains

`xcos/build_tandem_joint.sce` now builds its block list once inside a loop over
two gain sets, so the design diagram and the twin diagram cannot differ except in
those numbers. Both are 50 blocks and 69 links. Both are saved, reloaded and
simulated by the Xcos solver at a 1 us maximum step.

| Metric | Xcos, twin gains | Python, twin gains | Gap |
| --- | --- | --- | --- |
| Final position | 0.200000 rad | 0.200000 rad | 7.75e-14 rad |
| Overshoot | 0.0000 percent | 0.0000 percent | 3.87e-11 percent |
| Settled to 2 percent | 25.0 ms | 25.0 ms | under one grid step |
| Peak q current on this grid | 0.169991 A | 0.169823 A | 1.68e-04 A |
| Peak q voltage | 0.675057 V | 0.675040 V | 1.65e-05 V |

Worst sample by sample difference over the 120 shared rows: 6.05e-06 rad of
position, 4.35e-03 rad/s of speed, 1.68e-04 A of q current and 1.19e-04 V of q
voltage. The q current number is larger than the design diagram's 8.74e-06 A for
a reason that is in the sampling and not in the model: the twin loop peaks at
1.02 A instead of 0.30 A, the spike is narrower relative to its height, and a
5 ms grid therefore catches a different part of it in each tool. The design
diagram's bars are unchanged from stage 4 and the twin's are set at twice these
numbers.

The README said on stage 4 that the diagram ran on the twin's gains. It did not;
the script used the design gains and the sentence was wrong. Stage 5 made the
sentence true rather than deleting it, and `tests/test_xcos.py` now reads the
five twin constants out of the Scilab file and compares them with
`model/control.py`, so the two cannot drift apart again.

### The figure

`tools/make_figures.py` writes `docs/figures/step_response.svg`, 980 by 720, in
plain Python: no matplotlib, no numpy, no screenshot. Three panels, all computed
from the model when it runs:

- the 0.2 rad step for both gain sets, with the design diagram's 5 ms samples
  drawn on top of the Python curve they are compared with;
- time to settle against delay in whole windows, with the window counts that
  never settle marked on the axis, which is where 2 against 4 comes from;
- time to settle against current crossover at 150 us, which is the picture of the
  table above.

CI regenerates the file and fails if it differs from the commit, so the figure
cannot show numbers the model no longer produces.

### What stage 5 does not show, and what the project ends without

- The figure is a picture of the model. It is not a plot of anything measured.
- The delay is still one constant 50 us taken from the twin's own timing note.
  The twin's chain is 25 to 75 us depending on where the sample lands, and the
  sweep is in 50 us steps, so it brackets that spread but does not resolve it.
- No noise, jitter, dead time, bus ripple or encoder quantisation anywhere, in
  the loop or in the diagram. The twin has all five, and its own limit cycle
  starts earlier than 150 us because of them. This model's margin is the margin
  of four clean equations.
- The diagram still has no current limit, no voltage circle and no anti wind up,
  and it does not take the feed forward out of the PI budget. None of that acts
  in a 0.2 rad step at 0.44 V.
- The block layout has never been looked at. There is no editor and no display in
  the container that built it, so the positions in the script are unverified.
- The current clamp is on the reference, not the phase current, and a 0.05 A
  clamp measures 0.0603 A during the transient.
- Validation is model based, checked against TANDEM-SIM; running on the joint follows joint bring up.

The project is software complete here. What a bench would add is the list above,
and the first thing it would show is that the 50 us and the 150 us are both
optimistic.
