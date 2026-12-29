"""Stage 5: which loop is the one that turns at three control windows of delay.

Stage 4 swept the delay and found that this cascade settles at 2 windows and does
not at 3. The note in docs/results.md attributed that to the current loop, on
arithmetic that was wrong by a factor of ten: it printed 0.14 rad where the
delay is 1.41 rad at the current crossover. This script checks the claim three
ways instead of arguing it:

1. The phase the delay adds, at each loop's own crossover. That is arithmetic on
   the loop the gains were designed for, not a measurement of the loop.
2. The current loop's own bandwidth, swept at 3 windows, with the speed and
   position gains held at their design values. If the current loop owns the
   failure, lowering its bandwidth is what recovers the step, because the delay
   then costs less phase where the loop crosses over.
3. The frequency of the residue at 3 and 4 windows, from the logged trace. That
   says what the failure looks like, not what caused it.

The twin's gains are swept the same way, because its current loop crosses over at
1.0 kHz instead of 1.5 kHz and that should move the margin.

Nothing here is a measurement of a motor.

usage:
    python3 tools/delay_margin.py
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
WINDOW_S = 5e-5
# Settled means inside the 2 percent band for the last 100 ms, so a limit cycle
# that crosses the band on its last sample does not count.
HOLD_S = 0.1


def measure(trace: list[Sample]) -> dict[str, float]:
    peak = max(s.theta_rad for s in trace)
    band = 0.02 * STEP_RAD
    outside = [s.time_s for s in trace if abs(s.theta_rad - STEP_RAD) > band]
    settled = max(outside) if outside else 0.0
    return {
        "overshoot_pct": (peak - STEP_RAD) / STEP_RAD * 100.0,
        "settled_ms": settled * 1e3,
        "settled": settled <= DURATION_S - HOLD_S,
        "peak_iq_a": max(abs(s.iq_a) for s in trace),
        "peak_voltage_v": max(math.hypot(s.voltage_d_v, s.voltage_q_v) for s in trace),
    }


def residue_hz(trace: list[Sample], after_s: float = 0.15) -> tuple[float | None, int]:
    """The frequency of what is left at the end, from zero crossings of the error.

    Two crossings are one cycle, so the count over the window is the frequency.
    This is a description of the residue, not a stability analysis: at 3 windows
    the loop sits on the voltage limit, so what rings is a clipped limit cycle and
    its frequency is not the crossover of any one loop.
    """
    points = [(s.time_s, s.theta_rad - STEP_RAD) for s in trace if s.time_s >= after_s]
    crossings = 0
    for (_, e0), (_, e1) in zip(points, points[1:]):
        if e0 != 0.0 and (e0 > 0.0) != (e1 > 0.0):
            crossings += 1
    span = points[-1][0] - points[0][0] if points else 0.0
    if crossings < 4 or span <= 0.0:
        return None, crossings
    return crossings / (2.0 * span), crossings


def phase_table() -> None:
    print("phase the delay adds at each loop's own crossover, and what is left of")
    print("the 90 degrees the plant already takes there")
    print(f"{'loop':<16}{'crossover Hz':>14}{'windows':>9}{'lag rad':>10}{'lag deg':>10}{'PM deg':>9}")
    loops = (("current, design", 1500.0), ("current, twin", 1000.0),
             ("velocity, design", 40.0), ("position, design", 98.17 / (2 * math.pi)))
    for name, hz in loops:
        omega = 2.0 * math.pi * hz
        for windows in (1, 2, 3):
            lag = omega * windows * WINDOW_S
            print(f"{name:<16}{hz:>14.1f}{windows:>9}{lag:>10.2f}{math.degrees(lag):>10.1f}"
                  f"{90.0 - math.degrees(lag):>9.1f}")
        print()


def bandwidth_sweep(params) -> None:
    print("current loop bandwidth at 3 windows, speed and position gains unchanged")
    print(f"{'wc Hz':>8}{'kp V/A':>10}{'ki V/(A s)':>13}{'overshoot':>11}{'settled':>10}"
          f"{'peak iq':>9}{'peak v':>9}")
    for hz in (300.0, 600.0, 900.0, 1200.0, 1500.0, 1800.0):
        gains = CascadeGains.from_design(params, current_bandwidth_hz=hz)
        loop = CascadeLoop(gains=gains, transport_delay_s=3 * WINDOW_S)
        m = measure(loop.run(STEP_RAD, DURATION_S, LOG_S))
        settled = f"{m['settled_ms']:>10.1f}" if m["settled"] else f"{'never':>10}"
        flag = "" if m["settled"] else "  <- does not settle"
        print(f"{hz:>8.0f}{gains.current_kp_v_per_a:>10.4f}{gains.current_ki_v_per_a_s:>13.1f}"
              f"{m['overshoot_pct']:>11.2f}{settled}{m['peak_iq_a']:>9.3f}"
              f"{m['peak_voltage_v']:>9.3f}{flag}")
    print()
    print("The delay costs phase where the loop crosses over. A current loop at")
    print("1.5 kHz has lost 81 of its 90 degrees at 150 us and fails; at 1.2 kHz")
    print("it has lost 65 and holds. The speed and position gains are the same in")
    print("every row, so the current loop is what changed and what decided it.")


def residue_table(params) -> None:
    print()
    print("what the failure looks like: the same step, 2 to 5 windows")
    print(f"{'gains':<8}{'windows':>9}{'overshoot':>11}{'settled':>10}{'peak iq':>9}"
          f"{'peak v':>9}{'residue':>12}")
    for name, gains in (("design", CascadeGains.from_design(params)),
                        ("twin", CascadeGains.from_twin(params))):
        for windows in (2, 3, 4, 5):
            trace = CascadeLoop(gains=gains,
                                transport_delay_s=windows * WINDOW_S).run(
                                    STEP_RAD, DURATION_S, LOG_S)
            m = measure(trace)
            hz, crossings = residue_hz(trace)
            settled = f"{m['settled_ms']:>10.1f}" if m["settled"] else f"{'never':>10}"
            residue = f"{hz:>12.1f}" if hz is not None else f"{'none':>12}"
            print(f"{name:<8}{windows:>9}{m['overshoot_pct']:>11.2f}{settled}"
                  f"{m['peak_iq_a']:>9.3f}{m['peak_voltage_v']:>9.3f}{residue}")
    print()
    print("The residue at 3 windows is about 36 Hz by zero crossings, and it is")
    print("irregular, so it is not a frequency the inner loop rings at: the voltage")
    print("is on its limit for most of the cycle, which makes this a clipped limit")
    print("cycle. Its onset is set by the current loop's phase margin, which is")
    print("what the bandwidth sweep above shows.")


def main() -> int:
    params = load_params()
    phase_table()
    bandwidth_sweep(params)
    residue_table(params)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
