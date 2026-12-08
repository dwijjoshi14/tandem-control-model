# Results

Every number here is produced by this repository on the date and commit stated.
Nothing has been measured on hardware.

## Day 1, 2026-12-08

### Open loop agreement with the twin

`data/twin_open_loop.csv` is a 20 ms run of TANDEM-SIM's `IdealPlant` driven with
three fixed duty ratios: 0 to 10 ms on the beta axis, 10 to 15 ms with the bridge
at 50 percent on all three legs, 15 to 20 ms reversed. No controller is involved
at either end.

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
