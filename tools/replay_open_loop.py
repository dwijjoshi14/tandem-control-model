"""Replay the twin's open loop fixture through this plant.

data/twin_open_loop.csv is written by tools/twin_open_loop_probe.cpp, which
drives TANDEM-SIM's own plant with three fixed duty ratios and no controller.
This script applies the same duty ratios to model/plant.py and reports how far
the two independent integrations drift apart.

It is a check that two implementations of the same equations agree. It is not a
hardware result and it does not prove either model right: if both were wrong in
the same way this would still pass.

usage:
    python3 tools/replay_open_loop.py [data/twin_open_loop.csv]
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model.plant import JointPlant, load_params, phase_voltages  # noqa: E402

LOG_EVERY_US = 250
PLANT_STEP_S = 1e-6


def read_fixture(path: Path) -> list[dict[str, float]]:
    with path.open(newline="") as handle:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]


def replay(rows: list[dict[str, float]]) -> dict[str, float]:
    params = load_params()
    plant = JointPlant(params)

    errors_ia: list[float] = []
    errors_ib: list[float] = []
    errors_omega: list[float] = []
    errors_theta: list[float] = []

    for index, row in enumerate(rows):
        # A row is the state at its own timestamp, so compare first and advance
        # afterwards, LOG_EVERY_US plant steps per logged sample.
        errors_ia.append(plant.state.ia_a - row["ia_a"])
        errors_ib.append(plant.state.ib_a - row["ib_a"])
        errors_omega.append(plant.state.omega_rad_s - row["omega_rad_s"])
        errors_theta.append(plant.state.theta_rad - row["theta_rad"])
        if index == len(rows) - 1:
            break
        voltages = phase_voltages(params, row["duty_a"], row["duty_b"], row["duty_c"])
        for _ in range(LOG_EVERY_US):
            plant.step(*voltages, PLANT_STEP_S)

    def rms(values: list[float]) -> float:
        return math.sqrt(sum(v * v for v in values) / max(len(values), 1))

    return {
        "windows": float(len(rows)),
        "rms_ia_a": rms(errors_ia),
        "peak_ia_a": max((abs(v) for v in errors_ia), default=0.0),
        "peak_ib_a": max((abs(v) for v in errors_ib), default=0.0),
        "peak_omega_rad_s": max((abs(v) for v in errors_omega), default=0.0),
        "peak_theta_rad": max((abs(v) for v in errors_theta), default=0.0),
        "start_us": float(int(rows[0]["time_us"])),
        "end_us": float(int(rows[-1]["time_us"])),
    }


def main(argv: list[str]) -> int:
    path = Path(argv[1]) if len(argv) > 1 else ROOT / "data" / "twin_open_loop.csv"
    result = replay(read_fixture(path))
    print(f"fixture {path.name}: {int(result['windows'])} samples, "
          f"{result['start_us'] / 1000.0:.1f} to {result['end_us'] / 1000.0:.1f} ms")
    print(f"phase A current  rms {result['rms_ia_a']:.3e} A   peak {result['peak_ia_a']:.3e} A")
    print(f"phase B current  peak {result['peak_ib_a']:.3e} A")
    print(f"speed            peak {result['peak_omega_rad_s']:.3e} rad/s")
    print(f"angle            peak {result['peak_theta_rad']:.3e} rad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
