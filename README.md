# tandem-control-model

A block diagram control model of the [TANDEM-SIM](https://github.com/dwijjoshi14/Tandem-Sim)
haptic joint, built with free tools. No MATLAB, no Simulink, no licence.

**Status: day 3 of 5.** The reference plant is checked open loop against
TANDEM-SIM's own plant. The same motor is written a second time in the rotor
frame (d, q), and a position, velocity and current cascade runs over it. The
Xcos block diagram is here too: `xcos/build_tandem_joint.sce` builds it from
code and the Xcos solver runs it without a display, on the same 1 us step as the
Python plant. Its step response agrees with the Python cascade to 8.9e-06 rad of
position. What is still missing is the diagram editor and the `.zcos` writer, so
the saved file is Xcos's HDF5 container and not a `.zcos` zip;
[docs/toolchain.md](docs/toolchain.md) has the evidence either way. Nothing here
has been measured on hardware, and the repository says so wherever a number
appears.

## What is here

| Path | What it is |
| --- | --- |
| `model/plant.py` | three phase plant, 1 us forward Euler, no dependencies |
| `model/dq_plant.py` | the same motor in the rotor frame, average voltage input |
| `model/frames.py` | Clarke and Park conversions, amplitude invariant |
| `model/control.py` | position, velocity and current blocks, and the loop that runs them |
| `params/joint.json` | every constant, with its source or its ASSUMED mark |
| `data/twin_open_loop.csv` | the twin's own response to three fixed duty ratios |
| `tools/twin_open_loop_probe.cpp` | the probe that produced that fixture |
| `tools/replay_open_loop.py` | replays the fixture through the phase plant |
| `tools/replay_dq.py` | replays it through the dq plant, and shows the gap is the step |
| `tools/run_closed_loop.py` | runs a position step through the cascade |
| `xcos/build_tandem_joint.sce` | builds the block diagram, saves it, runs it, writes the CSV |
| `xcos/tandem_joint.sod` | the diagram as Xcos saves it, written by the script, not committed |
| `data/xcos_step.csv` | the diagram's step response, one row per 5 ms |
| `tools/compare_xcos.py` | the diagram against the Python model, sample by sample |
| `tests/` | 39 tests: identities, block arithmetic, the fixtures, the loops, the diagram |
| `docs/results.md` | what the numbers are, and what they are not |

## Four checks, in order of strength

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

**The block diagram against the Python model.** The diagram is the same motor and
the same three loops in Xcos blocks, clocked at 1 kHz, 2 kHz and 20 kHz, and run
by the Xcos solver at a 1 us step. Against the Python cascade on the same 5 ms
grid: worst difference 9.07e-06 rad of position, 1.26e-03 rad/s of speed,
4.85e-06 A of q axis current and 6.68e-05 V of q axis voltage. Overshoot
4.4569 percent against 4.4546, settling the same 40.0 ms. Two tools, one set of
equations, so this is a check on the diagram, not on the motor.

What the diagram does not have: the current limit, the voltage limit as a
circle, and anti wind up. None of them acts in this step, where the bridge peaks
at 0.63 V of 20.78 V and the current at 0.19 A of 6 A. The Python tests cover
them by forcing smaller limits. Day 4 adds the delay and the back EMF feed
forward.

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

A 0.2 rad position step settles to 2 percent in 41 ms with 4.47 percent
overshoot, no steady error and a peak of 0.63 V. That is a simulation of a
model, not a measurement of a motor, and the step is small enough that the
bridge never leaves its linear range.

## Run it

```bash
python3 -m unittest discover -s tests -v
python3 tools/replay_open_loop.py
python3 tools/replay_dq.py
python3 tools/run_closed_loop.py
python3 tools/compare_xcos.py
```

The block diagram needs Scilab 6.1 with the Xcos module, no display and no
licence. It builds, saves, reloads and simulates the diagram in about a second:

```bash
scilab-cli -f xcos/build_tandem_joint.sce -quit
```

It writes `xcos/tandem_joint.sod` and `data/xcos_step.csv`. Rebuild the two and
the tests compare the fresh response with `model/control.py` again.

Python 3.12, standard library only. To regenerate the fixture you need a
Tandem-Sim checkout and a C++20 compiler:

```bash
g++ -std=c++20 -O2 -I sim/include tools/twin_open_loop_probe.cpp \
    build/sim/libtsim_sim.a -o /tmp/twin_probe
/tmp/twin_probe data/twin_open_loop.csv
```

## Plan

| Day | Work | State |
| --- | --- | --- |
| 1 | plant, parameters, open loop check against the twin | done |
| 2 | dq average plant, controller blocks, fixture through the loop | done |
| 3 | Xcos block diagram, built and run headless through the Xcos solver | done |
| 4 | delay, back EMF feed forward, the twin's own gains | not started |
| 5 | results, figures, CI cross check | not started |

Every day ends with a commit and with the numbers it produced written down.
