"""Stage 4: what the delay, the feed forward and the twin's gains each do.

Two tables, from the same plant and the same 0.2 rad step:

1. Four variants, so each change is attributed and not bundled: no delay and no
   feed forward (the stage 2 loop), delay only, feed forward only, both. Then the
   twin's own gains with all of it.
2. A delay sweep in whole control windows, 0 to 16, which is where this cascade
   stops settling. That number is the delay margin of the loop as it is built,
   not of a continuous model of it.

Nothing here is a measurement of a motor. These are four equations in a loop.

usage:
    python3 tools/sweep_delay.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model.control import CascadeGains, CascadeLoop, Sample  # noqa: E402
from model.plant import load_params  # noqa: E402

STEP_RAD = 0.2
DURATION_S = 0.6
LOG_S = 2e-4
# A step counts as settled only if it stays inside the band for the last 100 ms.
# Without that hold, a limit cycle that crosses the band on its last sample is
# reported as settled, which it is not.
HOLD_S = 0.1


def measure(trace: list[Sample], step: float = STEP_RAD) -> dict[str, float]:
    final = trace[-1].theta_rad
    peak = max(sample.theta_rad for sample in trace)
    band = 0.02 * step
    outside = [s.time_s for s in trace if abs(s.theta_rad - step) > band]
    settled = max(outside) if outside else 0.0
    return {
        "final_error_rad": abs(step - final),
        "overshoot_pct": (peak - step) / step * 100.0,
        "settled_ms": settled * 1e3,
        # Nothing is "settled" if it is still outside the band, and nothing is
        # settled if it only got inside for the last few samples either, so the
        # column says "never" instead of printing a time near the end.
        "settled": settled <= DURATION_S - HOLD_S,
        "peak_iq_a": max(abs(s.iq_a) for s in trace),
        "peak_id_a": max(abs(s.id_a) for s in trace),
        "peak_voltage_v": max(math.hypot(s.voltage_d_v, s.voltage_q_v) for s in trace),
    }


def run(gains: CascadeGains, delay_ms: float, feed_forward: bool) -> dict[str, float]:
    loop = CascadeLoop(gains=gains, transport_delay_s=delay_ms * 1e-3,
                       feed_forward=feed_forward)
    return measure(loop.run(STEP_RAD, DURATION_S, LOG_S))


def variant_table() -> None:
    params = load_params()
    design = CascadeGains.from_design(params)
    twin = CascadeGains.from_twin(params)
    rows = [
        ("stage 2 loop: no delay, no ff", run(design, 0.0, False)),
        ("delay 50 us only", run(design, 0.05, False)),
        ("feed forward only", run(design, 0.0, True)),
        ("delay and feed forward", run(design, 0.05, True)),
        ("twin gains, delay and ff", run(twin, 0.05, True)),
    ]
    print(f"position step {STEP_RAD} rad, {DURATION_S} s, logged every {LOG_S * 1e3:.1f} ms")
    print()
    head = f"{'variant':<28}{'overshoot':>10}{'settled':>10}{'final err':>12}{'peak iq':>10}{'peak id':>10}{'peak v':>10}"
    print(head + "  units")
    print(f"{'':<28}{'percent':>10}{'ms':>10}{'rad':>12}{'A':>10}{'A':>10}{'V':>10}")
    for name, m in rows:
        settled = f"{m['settled_ms']:>10.1f}" if m["settled"] else f"{'never':>10}"
        print(f"{name:<28}{m['overshoot_pct']:>10.2f}{settled}{m['final_error_rad']:>12.2e}"
              f"{m['peak_iq_a']:>10.4f}{m['peak_id_a']:>10.5f}{m['peak_voltage_v']:>10.3f}")


def delay_sweep() -> None:
    params = load_params()
    design = CascadeGains.from_design(params)
    print()
    print("delay margin, design gains, feed forward on")
    print(f"{'windows':>8}{'delay us':>10}{'overshoot':>12}{'settled':>10}{'peak iq':>10}{'peak v':>10}")
    for windows in (0, 1, 2, 3, 4, 6, 8, 12, 16):
        m = run(design, windows * 0.05, True)
        settled = f"{m['settled_ms']:>10.1f}" if m["settled"] else f"{'never':>10}"
        flag = "" if m["settled"] else "  <- does not settle"
        print(f"{windows:>8}{windows * 50:>10}{m['overshoot_pct']:>12.2f}{settled}"
              f"{m['peak_iq_a']:>10.4f}{m['peak_voltage_v']:>10.3f}{flag}")


if __name__ == "__main__":
    variant_table()
    delay_sweep()
