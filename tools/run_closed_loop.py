"""Run the cascade controller over the dq plant and print what it did.

This is a simulation of a model. Nothing here is a measurement of a motor.

usage:
    python3 tools/run_closed_loop.py [--step 0.2] [--seconds 0.6]
                                     [--delay-ms 0.05] [--no-feedforward]
                                     [--gains design|twin]
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model.control import CascadeGains, CascadeLoop  # noqa: E402
from model.plant import load_params  # noqa: E402


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", type=float, default=0.2, help="position step in rad")
    parser.add_argument("--seconds", type=float, default=0.6)
    parser.add_argument("--delay-ms", type=float, default=0.05,
                        help="transport delay in ms, a whole number of 50 us windows")
    parser.add_argument("--no-feedforward", action="store_true",
                        help="run without the back EMF and coupling feed forward")
    parser.add_argument("--gains", choices=["design", "twin"], default="design",
                        help="design formula gains, or the twin's own gains")
    args = parser.parse_args(argv[1:])

    params = load_params()
    gains = (CascadeGains.from_design(params) if args.gains == "design"
             else CascadeGains.from_twin(params))
    loop = CascadeLoop(params, gains, transport_delay_s=args.delay_ms * 1e-3,
                       feed_forward=not args.no_feedforward)
    trace = loop.run(args.step, args.seconds, log_every_s=2e-4)

    final = trace[-1]
    peak = max(sample.theta_rad for sample in trace)
    band = 0.02 * args.step
    outside = [s.time_s for s in trace if abs(s.theta_rad - args.step) > band]

    print(f"plant: {params.pole_pairs} pole pairs, L {params.inductance_phase_h * 1e6:.1f} uH, "
          f"R {params.resistance_phase_ohm:.3f} ohm, Kt {params.torque_constant_nm_per_a:.5f} N m/A")
    print(f"gains: current kp {gains.current_kp_v_per_a:.4f} V/A, ki {gains.current_ki_v_per_a_s:.1f} V/(A s)")
    print(f"       velocity kp {gains.velocity_kp_a_per_rad_s:.5f} A/(rad/s), ki {gains.velocity_ki_a_per_rad:.5f} A/rad")
    print(f"       position kp {gains.position_kp_1_per_s:.2f} 1/s")
    print(f"       limits  {gains.current_limit_a:.1f} A, {gains.voltage_limit_v:.2f} V")
    print(f"       delay   {loop.transport_delay_s * 1e6:.1f} us "
          f"({loop.delay.windows} control windows), feed forward "
          f"{'on' if loop.feed_forward else 'off'}")
    print()
    print(f"position step {args.step:.3f} rad over {args.seconds:.2f} s")
    print(f"  final position      {final.theta_rad:.6f} rad   error {args.step - final.theta_rad:+.2e} rad")
    print(f"  overshoot           {(peak - args.step) / args.step * 100:.2f} percent")
    print(f"  settled to 2 pct at {max(outside, default=0.0) * 1e3:.1f} ms")
    print(f"  peak q current      {max(abs(s.iq_a) for s in trace):.4f} A")
    print(f"  peak d current      {max(abs(s.id_a) for s in trace):.5f} A")
    print(f"  peak voltage        {max(math.hypot(s.voltage_d_v, s.voltage_q_v) for s in trace):.3f} V")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
