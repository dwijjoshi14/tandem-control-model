# tandem-control-model

A block diagram control model of the [TANDEM-SIM](https://github.com/dwijjoshi14/Tandem-Sim)
haptic joint, built with free tools. No MATLAB, no Simulink, no licence.

**Status: day 1 of 5.** The reference plant is written and checked, open loop,
against TANDEM-SIM's own plant. The block diagram is day 2 and is not in this
repository yet, because Scilab cannot be installed in the environment this was
built in (see [docs/toolchain.md](docs/toolchain.md)). Nothing here has been
measured on hardware, and the repository says so wherever a number appears.

## What is here

| Path | What it is |
| --- | --- |
| `model/plant.py` | three phase plant, 1 us forward Euler, no dependencies |
| `params/joint.json` | every constant, with its source or its ASSUMED mark |
| `data/twin_open_loop.csv` | the twin's own response to three fixed duty ratios |
| `tools/twin_open_loop_probe.cpp` | the probe that produced that fixture |
| `tools/replay_open_loop.py` | replays the fixture through the Python plant |
| `tests/test_plant.py` | 8 tests: identities, a step response, the replay |
| `docs/results.md` | what today's numbers are, and what they are not |

## The open loop check

The point of day 1 is that two implementations of the same equations agree
before anything is built on top of them. `tools/twin_open_loop_probe.cpp` drives
TANDEM-SIM's `IdealPlant` with three fixed duties, no controller, and logs phase
current, speed and angle. `tools/replay_open_loop.py` feeds the same duties to
`model/plant.py` and compares, sample by sample.

```
phase A current  rms 8.766e-06 A   peak 4.919e-05 A   (peak current 6.629 A)
speed            peak 8.779e-04 rad/s                  (peak speed 163.85 rad/s)
angle            peak 9.120e-07 rad
```

That is 7 parts per million of the peak current, and the residual is the
fixture's three decimal duty ratios against the twin's single precision ones,
not a difference in the physics. The test asserts a bar tight enough that a real
model difference would fail it.

What this does **not** show: that either model is right. If both were wrong the
same way the check would still pass. It is a regression guard on the parameter
set and the conventions, and nothing more.

## Run it

```bash
python3 -m unittest discover -s tests -v
python3 tools/replay_open_loop.py
```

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
| 2 | Xcos block diagram of the same plant, checked against this plant | not started |
| 3 | controller blocks at the twin's gains, delay case reproduced | not started |
| 4 | hardware in the loop note, marked unverified | not started |
| 5 | results, figures, CI cross check | not started |

Every day ends with a commit and with the numbers it produced written down.
