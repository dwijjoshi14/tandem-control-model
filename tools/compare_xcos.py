"""Compare the Xcos step responses with the Python cascade controller.

data/xcos_step.csv and data/xcos_step_twin.csv are written by
xcos/build_tandem_joint.sce: the same block diagram twice, once on the gains the
design formula gives and once on the gains the twin's firmware commissions, both
with the 50 us transport delay and the feed forward, run by the Xcos solver at a
1 us step. This script runs the Python cascade with the matching gains, at the
same reference, the same limits, the same delay and the same feed forward, and
puts each pair side by side.

The two are the same equations in two tools, not a measurement. Agreement here
is a regression guard on the diagram: it says the block diagram has not drifted
away from the model the tests cover.

usage:
    python3 tools/compare_xcos.py [--variant design|twin|both]
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model.control import CascadeGains, CascadeLoop  # noqa: E402
from model.plant import load_params  # noqa: E402

STEP_RAD = 0.2
DURATION_S = 0.6
DATA = ROOT / "data"


@dataclass(frozen=True)
class Variant:
    """One diagram, its CSV, and the gains the Python side must use."""

    name: str
    csv_path: Path
    gains: str  # "design" or "twin"

    def python_rows(self) -> list[dict[str, float]]:
        return python_at(gains=self.gains)


VARIANTS = (
    Variant("design", DATA / "xcos_step.csv", "design"),
    Variant("twin", DATA / "xcos_step_twin.csv", "twin"),
)

CSV_PATH = VARIANTS[0].csv_path  # kept for the stage 3 callers


@dataclass(frozen=True)
class Metric:
    name: str
    xcos: float
    python: float
    unit: str

    @property
    def gap(self) -> float:
        return abs(self.xcos - self.python)


def load_xcos(path: Path = CSV_PATH) -> list[dict[str, float]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(handle)]


def python_at(sample_s: float = 5e-3, gains: str = "design") -> list[dict[str, float]]:
    """The cascade, logged at the same 5 ms grid the diagram writes on."""
    params = load_params()
    chosen = (CascadeGains.from_design(params) if gains == "design"
              else CascadeGains.from_twin(params))
    loop = CascadeLoop(params, chosen)
    trace = loop.run(STEP_RAD, DURATION_S, log_every_s=sample_s)
    return [{"time_s": s.time_s, "theta_rad": s.theta_rad, "omega_rad_s": s.omega_rad_s,
             "iq_a": s.iq_a, "vq_v": s.voltage_q_v} for s in trace]


def metrics(rows: list[dict[str, float]]) -> list[Metric]:
    """The numbers a reviewer asks for, from one trace."""
    final = rows[-1]["theta_rad"]
    peak = max(row["theta_rad"] for row in rows)
    band = 0.02 * STEP_RAD
    outside = [row["time_s"] for row in rows if abs(row["theta_rad"] - STEP_RAD) > band]
    settled = max(outside) if outside else 0.0
    return [
        Metric("final position", final, 0.0, "rad"),
        Metric("overshoot", (peak - STEP_RAD) / STEP_RAD * 100.0, 0.0, "percent"),
        Metric("settled to 2 percent", settled * 1e3, 0.0, "ms"),
        Metric("peak iq", max(abs(row["iq_a"]) for row in rows), 0.0, "A"),
        Metric("peak vq", max(abs(row["vq_v"]) for row in rows), 0.0, "V"),
    ]


def compare(xcos_rows: list[dict[str, float]],
            python_rows: list[dict[str, float]]) -> tuple[list[tuple[str, float]], list[Metric]]:
    """Sample by sample on the times both traces share."""
    by_time = {round(row["time_s"], 9): row for row in python_rows}
    gaps: list[tuple[str, float]] = []
    for channel in ("theta_rad", "omega_rad_s", "iq_a", "vq_v"):
        worst = 0.0
        for row in xcos_rows:
            other = by_time.get(round(row["time_s"], 9))
            if other is None:
                continue
            worst = max(worst, abs(row[channel] - other[channel]))
        gaps.append((channel, worst))

    xcos_metrics = metrics(xcos_rows)
    python_metrics = metrics(python_rows)
    paired = [Metric(m.name, m.xcos, p.xcos, m.unit)
              for m, p in zip(xcos_metrics, python_metrics)]
    return gaps, paired


def report(variant: Variant) -> None:
    xcos_rows = load_xcos(variant.csv_path)
    python_rows = variant.python_rows()
    gaps, paired = compare(xcos_rows, python_rows)

    print(f"{variant.name} gains: xcos rows {len(xcos_rows)}, "
          f"python rows {len(python_rows)}")
    print()
    print("worst difference over the shared 5 ms grid")
    for channel, gap in gaps:
        print(f"  {channel:<12} {gap:.3e}")
    print()
    print(f"{'metric':<22}{'xcos':>12}{'python':>12}{'gap':>12}  unit")
    for m in paired:
        print(f"{m.name:<22}{m.xcos:>12.6f}{m.python:>12.6f}{m.gap:>12.2e}  {m.unit}")
    print()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=["design", "twin", "both"], default="both")
    args = parser.parse_args(argv)

    chosen = [v for v in VARIANTS if args.variant in ("both", v.name)]
    for variant in chosen:
        report(variant)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
