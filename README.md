# tandem-control-model

A block diagram control model of the [TANDEM-SIM](https://github.com/dwijjoshi14/Tandem-Sim)
haptic joint, built with free tools. No MATLAB, no Simulink, no licence.

**Status: complete.** The reference plant is checked open
loop against TANDEM-SIM's own plant. The same motor is written a second time in
the rotor frame (d, q), and a position, velocity and current cascade runs over
it, with the twin's own 50 us sample to actuation delay and with back EMF and
cross coupling feed forward. The Xcos block diagram is here too:
`xcos/build_tandem_joint.sce` builds it from code twice, once on the gains the
design formula gives and once on the gains the twin's firmware commissions, with
the same delay and the same feed forward, and the Xcos solver runs both without a
display on the same 1 us step as the Python plant. Each diagram agrees with the
matching Python run to 1.0e-05 rad of position.

![The 0.2 rad position step on both gain sets, what the delay costs, and which loop turns at 150 us](docs/figures/step_response.svg)

The figure is written by `tools/make_figures.py`, which needs nothing but Python.

![Current loop Bode plot: magnitude and phase for the design and twin gains, with the 50 us delay](docs/figures/current_loop_bode.svg)

The Bode plot is the current loop on its own, `(kp + ki/s) / (R + sL)` with
the 50 us transport delay, for both gain sets. Without the delay the phase
sits at -90 degrees because the PI zero cancels the winding pole; the delay
is what leaves 63 degrees of margin at the design crossover of 1.5 kHz and
72 degrees at the twin's 1.0 kHz. `python3 tools/make_bode.py` rewrites it,
standard library only, and `tests/test_bode.py` pins those four numbers.
CI regenerates it and fails if the committed file has drifted.

The diagram editor and the `.zcos` writer are the next step for the Xcos side:
the saved file is Xcos's HDF5 container. Results here come from the model and
its agreement checks against TANDEM-SIM.

## Live demo

[Run the live panel](https://dwijjoshi14.github.io/demos/tandem-control-model/). It is a browser port of `model/control.py` and the dq plant: change the gains or load the shared Tandem capture and the step response, settling time, overshoot, peak current and peak voltage recompute live. The standalone page and its shared capture file are in [`demo/`](demo/).

- **What is real:** the Python model, controller blocks and the Xcos diagram built from code; `python3 -m unittest discover -s tests -v` runs 69 tests, and the Xcos diagram agrees with the Python run to 1.0e-05 rad of position. The live panel is a browser port of that same cascade and plant.
- **What is simulated:** everything here and in the browser panel is a simulation of the twin's joint. The delay is the constant taken from the twin.
- **How to run:** the commands under Run it below work with Python 3.12 and the standard library; the Xcos diagram needs Scilab 6.1. The browser panel opens from the link above or from `demo/tandem-control-model/index.html` served as a static file.

Story page: https://dwijjoshi14.github.io/#/work/tandem-control-model · Portfolio: https://dwijjoshi14.github.io/

## What is here

| Path | What it is |
| --- | --- |
| `model/plant.py` | three phase plant, 1 us forward Euler, no dependencies |
| `model/dq_plant.py` | the same motor in the rotor frame, average voltage input |
| `model/frames.py` | Clarke and Park conversions, amplitude invariant |
| `model/control.py` | position, velocity and current blocks, the delay, the feed forward, and the loop that runs them |
| `params/joint.json` | every constant, with its source or its ASSUMED mark |
| `data/twin_open_loop.csv` | the twin's own response to three fixed duty ratios |
| `tools/twin_open_loop_probe.cpp` | the probe that produced that fixture |
| `tools/replay_open_loop.py` | replays the fixture through the phase plant |
| `tools/replay_dq.py` | replays it through the dq plant, and shows the gap is the step |
| `tools/run_closed_loop.py` | runs a position step through the cascade, with or without each block |
| `tools/sweep_delay.py` | what the delay and the feed forward each do, and the delay margin |
| `tools/delay_margin.py` | which loop the delay turns, and at how many windows |
| `tools/make_figures.py` | writes `docs/figures/step_response.svg`, standard library only |
| `tools/make_bode.py` | writes `docs/figures/current_loop_bode.svg`, standard library only |
| `xcos/build_tandem_joint.sce` | builds both diagrams, saves them, runs them, writes the CSVs |
| `xcos/tandem_joint.sod`, `xcos/tandem_joint_twin.sod` | the diagrams as Xcos saves them, written by the script, not committed |
| `data/xcos_step.csv` | the design-gain diagram's step response, one row per 5 ms |
| `data/xcos_step_twin.csv` | the twin-gain diagram's step response, same grid |
| `tools/compare_xcos.py` | each diagram against the Python model, sample by sample |
| `tests/` | 69 tests: identities, block arithmetic, the delay, the feed forward, the gains, the margin, the fixtures, the loops, both diagrams, the figure |
| `docs/results.md` | what the numbers are, and what they are not |

## Five checks, in order of strength

**The phase plant against the twin.** `tools/twin_open_loop_probe.cpp` drives
TANDEM-SIM's `IdealPlant` with three fixed duties, no controller, and logs phase
current, speed and angle. `tools/replay_open_loop.py` feeds the same duties to
`model/plant.py` and compares, sample by sample: 7 parts per million of the peak
current. That residual is the fixture's three decimal duties against the twin's
single precision ones.

**The dq plant against the same fixture.** `tools/replay_dq.py` asks whether the
motor written as two currents and a rotation lands on the same numbers: 7.54e-03 A
peak phase current error, 0.11 percent of the 6.6 A peak. This gap cannot go to
zero at a fixed step, because the dq plant holds the rotor frame still for one
1 us step and the phase plant lets it turn. So the script can halve the step:

```
1 us      dq against phase plant  3.014e-03 A
250 ns                            7.530e-04 A
62.5 ns                           1.882e-04 A
```

Four times the resolution, four times less gap. That is a discretisation. A
model difference would not shrink, and the test fails if it does not shrink.

**The controller against the fixture.** `CascadeLoop.run` takes the same three
duty vectors with the controller bypassed. Worst phase current error over the 80
samples: 7.54e-03 A, the same as the dq plant alone. So the frame conversions and
the split into three rates did not change the plant they were built on.

**The block diagram against the Python model.** Each diagram is the same motor
and the same three loops in Xcos blocks, clocked at 1 kHz, 2 kHz and 20 kHz, with
the 50 us delay as a clocked `1/z` and the feed forward as the same three terms,
run by the Xcos solver at a 1 us step. On the same 5 ms grid:

| | design gains | twin gains |
| --- | --- | --- |
| Worst position difference | 1.01e-05 rad | 6.05e-06 rad |
| Worst speed difference | 1.59e-03 rad/s | 4.35e-03 rad/s |
| Worst q current difference | 8.74e-06 A | 1.68e-04 A |
| Worst q voltage difference | 4.72e-05 V | 1.19e-04 V |
| Overshoot, Xcos against Python | 1.7894 against 1.7882 percent | none above the reference, both |
| Settled to 2 percent | 20.0 ms, both | 25.0 ms, both |

Two tools, one set of equations, so this is a check on the diagram, not on the
motor. The twin set's q current bar is wider because its peak is five times
larger and a 5 ms sampler cuts the spike into fewer points.

**Which loop the delay turns.** `tools/delay_margin.py` checks the stage 4 claim
that the inner current loop owns the delay margin, instead of repeating it. The
delay adds `w tau` of phase at a loop's own crossover, and the plant there is
already 90 degrees down:

| Loop | Crossover | 1 window | 2 windows | 3 windows |
| --- | --- | --- | --- | --- |
| current, design | 1.5 kHz | 63 degrees left | 36 | 9 |
| current, twin | 1.0 kHz | 72 degrees left | 54 | 36 |
| velocity, design | 40 Hz | 89.3 degrees left | 88.6 | 87.8 |

Then the same 150 us of delay with the current bandwidth swept and the speed and
position gains held: at 1500 Hz the step never settles, at 1200 Hz it settles in
22.2 ms, at 900 Hz in 22.2 ms and at 300 Hz in 21.4 ms. One number changed, so
the current loop is what decides it. The twin's own gains, at 1.0 kHz, hold to 4
windows where the design gains stop at 2.

What the diagram does not have: the current limit, the voltage limit as a
circle, anti wind up, and the PI budget that the feed forward takes out of in
`model/control.py`. None of them acts in this step, where the bridge peaks at
0.44 V of 20.78 V and the current at 0.30 A of 6 A. The Python tests cover the
limits by forcing smaller ones.

## The controller

| Loop | Rate | Block | Gains |
| --- | --- | --- | --- |
| position | 1 kHz | proportional | 98.17 1/s |
| velocity | 2 kHz | PI | 0.01254 A/(rad/s), 0.05452 A/rad |
| current, d and q | 20 kHz | PI | 2.4127 V/A, 2742.6 V/(A s) |

The gains are designed from `params/joint.json`, not tuned by eye: `kp = L wc`
and `ki = R wc` cancel the winding pole and leave `wc/s`, with `wc` at 1.5 kHz.
The velocity loop cancels the mechanical pole the same way at 40 Hz, and the
position gain places the closed loop at 0.8 damping. Voltage is limited as a
circle at `bus / sqrt(3)`, the linear range of the bridge, and the current
reference is limited at 6 A. The integral holds instead of winding up when the
output is at a limit.

`CascadeGains.from_twin` is the other option: the gains the twin's firmware
commissions, quoted from `firmware/src/firmware.c`, 1.61 V/A and 1830 V/(A s) on
the current, 0.0313 A/(rad/s) and 2.95 A/rad on the speed, 157 1/s on the
position. The firmware scales the speed gains by an inertia ratio and a
crossover ratio; both are exactly 1.0 for a bare rotor, so what runs here is
what runs there. Both diagrams carry the same four numbers.

The loop carries two more things. One control window of delay on the commanded
voltage, 50 us, which is the mean of the twin's own 25 to 75 us sample to
actuation chain, so the model sees the phase lag the twin measures instead of a
controller with a free hand. And the back EMF and cross coupling feed forward,
the same three terms the firmware adds, which leaves the current PI the
resistive drop and the transient.

A 0.2 rad position step, with the delay and the feed forward in, settles to
2 percent in 22 ms with 1.82 percent overshoot, 2.04e-08 rad of final error
and a peak of 0.44 V. Without either block it is 41 ms and 4.47 percent. With
the twin's gains it settles in 25 ms with no overshoot above the reference and
1.02 A of peak q current. All of that is a simulation of a model, not a
measurement of a motor, and the step is small enough that the bridge never
leaves its linear range.

The delay margin is 2 control windows on the design gains and 4 on the twin's.
At 3 windows, 150 us, the design cascade stops settling and the voltage sits on
its limit. The current loop is the one that turns: 150 us is 1.41 rad of phase at
its 1.5 kHz crossover, 81 of the 90 degrees the plant has already taken, and
`tools/delay_margin.py` shows that lowering that crossover is what recovers the
step.

## Run it

```bash
python3 -m unittest discover -s tests -v
python3 tools/replay_open_loop.py
python3 tools/replay_dq.py
python3 tools/run_closed_loop.py
python3 tools/sweep_delay.py
python3 tools/delay_margin.py
python3 tools/compare_xcos.py
python3 tools/make_figures.py
python3 tools/make_bode.py
```

The block diagram needs Scilab 6.1 with the Xcos module, no display and no
licence. It builds, saves, reloads and simulates both gain sets in about two
seconds:

```bash
scilab-cli -f xcos/build_tandem_joint.sce -quit
```

It writes `xcos/tandem_joint.sod` and `xcos/tandem_joint_twin.sod`, plus
`data/xcos_step.csv` and `data/xcos_step_twin.csv`. Rebuild them and the tests
compare both fresh responses with `model/control.py` again.

Python 3.12, standard library only. To regenerate the fixture you need a
Tandem-Sim checkout and a C++20 compiler:

```bash
g++ -std=c++20 -O2 -I sim/include tools/twin_open_loop_probe.cpp \
    build/sim/libtsim_sim.a -o /tmp/twin_probe
/tmp/twin_probe data/twin_open_loop.csv
```

## Plan

| Stage | Work | State |
| --- | --- | --- |
| 1 | plant, parameters, open loop check against the twin | done |
| 2 | dq average plant, controller blocks, fixture through the loop | done |
| 3 | Xcos block diagram, built and run headless through the Xcos solver | done |
| 4 | delay, back EMF feed forward, the twin's own gains | done |
| 5 | the current loop's delay margin, the twin-gain diagram, the figure, the final numbers | done |

Every stage ends with a commit and with the numbers it produced written down.

## Scope and next step

This is a control model checked against TANDEM-SIM: plant, cascade, delay and
feed forward, with the Xcos diagram built from code. Sensor noise, dead time,
bus ripple and encoder quantisation are the next modelling additions, and the
`.zcos` writer is the next step on the Xcos side. Running the cascade on the
joint follows joint bring up.

## CAD model and simulation

![Simulation](docs/figures/simulation.gif)

Validated in simulation: 69 tests pass with 1 skipped. The portfolio CAD model is in [`cad/`](cad/): a parametric CadQuery assembly with 58 named parts and 34,080 triangles ([`tandem-control-model.glb`](cad/tandem-control-model.glb), [`tandem-control-model.step.gz`](cad/tandem-control-model.step.gz)), designed, modelled and validated against its intended extents of 360 x 210 x 170 mm.
