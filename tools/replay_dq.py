"""Replay the twin's fixture through the dq average plant.

data/twin_open_loop.csv was written by tools/twin_open_loop_probe.cpp, which
drives TANDEM-SIM's own phase plant with three fixed duties. model/plant.py
already reproduces it, and this script asks the harder question: does the same
model, written in the rotor frame as two currents and a rotation, still land on
those numbers?

If the answer were no, the controller code in model/control.py would be designed
for a plant that does not exist.

The dq plant cannot be identical to the phase plant: it holds the rotor frame
still for one step, the phase plant lets the rotor turn. That difference is
first order in omega_e dt, so `--dt` is here to show it shrinking when the step
shrinks. A gap that stayed the same size at a smaller step would be a model
difference, not a discretisation.

usage:
    python3 tools/replay_dq.py [--dt 1e-6] [--rows N] [data/twin_open_loop.csv]
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from model.dq_plant import DqAveragePlant  # noqa: E402
from model.plant import JointPlant, load_params, phase_voltages  # noqa: E402
from replay_open_loop import LOG_EVERY_US, read_fixture  # noqa: E402


def replay(rows: list[dict[str, float]], dt: float = 1e-6) -> dict[str, float]:
    """Two integrations of the same fixture: rotor frame and phase frame."""
    params = load_params()
    dq_plant = DqAveragePlant(params)
    phase_plant = JointPlant(params)

    errors_ia: list[float] = []
    errors_ib: list[float] = []
    errors_omega: list[float] = []
    errors_theta: list[float] = []
    frame_gap_ia: list[float] = []

    for index, row in enumerate(rows):
        ia, ib, _ = dq_plant.phase_currents()
        state = dq_plant.state
        errors_ia.append(ia - row["ia_a"])
        errors_ib.append(ib - row["ib_a"])
        errors_omega.append(state.omega_rad_s - row["omega_rad_s"])
        errors_theta.append(state.theta_rad - row["theta_rad"])
        frame_gap_ia.append(ia - phase_plant.state.ia_a)

        if index == len(rows) - 1:
            break
        duty_a, duty_b, duty_c = row["duty_a"], row["duty_b"], row["duty_c"]
        voltages = phase_voltages(params, duty_a, duty_b, duty_c)
        steps = int(round(LOG_EVERY_US * 1e-6 / dt))
        for _ in range(steps):
            dq_plant.step_duties(duty_a, duty_b, duty_c, dt)
            phase_plant.step(*voltages, dt)

    def rms(values: list[float]) -> float:
        return math.sqrt(sum(v * v for v in values) / max(len(values), 1))

    return {
        "samples": float(len(rows)),
        "rms_ia_a": rms(errors_ia),
        "peak_ia_a": max((abs(v) for v in errors_ia), default=0.0),
        "peak_ib_a": max((abs(v) for v in errors_ib), default=0.0),
        "peak_omega_rad_s": max((abs(v) for v in errors_omega), default=0.0),
        "peak_theta_rad": max((abs(v) for v in errors_theta), default=0.0),
        "frame_gap_ia_a": max((abs(v) for v in frame_gap_ia), default=0.0),
    }


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", nargs="?", default=str(ROOT / "data" / "twin_open_loop.csv"))
    parser.add_argument("--dt", type=float, default=1e-6, help="plant step in seconds")
    parser.add_argument("--rows", type=int, default=0, help="only the first N rows")
    args = parser.parse_args(argv[1:])

    path = Path(args.fixture)
    rows = read_fixture(path)
    if args.rows:
        rows = rows[: args.rows]
    result = replay(rows, args.dt)
    print(f"fixture {path.name}: {int(result['samples'])} samples, plant step {args.dt:.2e} s")
    print(f"phase A current  rms {result['rms_ia_a']:.3e} A   peak {result['peak_ia_a']:.3e} A")
    print(f"phase B current  peak {result['peak_ib_a']:.3e} A")
    print(f"speed            peak {result['peak_omega_rad_s']:.3e} rad/s")
    print(f"angle            peak {result['peak_theta_rad']:.3e} rad")
    print(f"dq against the phase plant, phase A peak {result['frame_gap_ia_a']:.3e} A")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
