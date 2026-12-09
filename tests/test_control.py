"""Tests for the cascade controller over the dq plant.

Run with:
    python3 -m unittest discover -s tests -v

Two kinds of test here. The blocks are tested on their own against arithmetic
anyone can check on paper. The closed loop is tested against the behaviour it
was designed for: a step that settles, an overshoot that stays small, a current
that never exceeds its limit.

The fixture test is the one that ties yesterday to today. With the controller
bypassed, the loop code has to reproduce the twin's open loop numbers. If it
did, the frame conversions and the rate split did not change the plant. If it
did not, the controller would be built on a broken path.
"""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from model.control import CascadeGains, CascadeLoop, PIController  # noqa: E402
from model.frames import limit_vector  # noqa: E402
from model.plant import load_params  # noqa: E402
from replay_open_loop import read_fixture  # noqa: E402

POSITION_STEP_RAD = 0.2


def probe_duties(time_s: float) -> tuple[float, float, float]:
    """The three duty vectors of tools/twin_open_loop_probe.cpp, by time."""
    if time_s < 10e-3:
        return 0.45, 0.60, 0.40
    if time_s < 15e-3:
        return 0.50, 0.50, 0.50
    return 0.55, 0.40, 0.60


class PIBlockTest(unittest.TestCase):
    def test_proportional_only_output(self) -> None:
        pi = PIController(kp=2.0, ki=0.0)
        self.assertAlmostEqual(pi.update(1.5, 1e-4), 3.0, places=12)

    def test_integral_removes_a_steady_error(self) -> None:
        pi = PIController(kp=1.0, ki=100.0)
        for _ in range(1000):
            out = pi.update(1.0, 1e-4)
        self.assertGreater(out, 1.99)

    def test_the_integral_does_not_wind_up_at_the_limit(self) -> None:
        pi = PIController(kp=1.0, ki=1000.0, out_min=-1.0, out_max=1.0)
        for _ in range(1000):
            pi.update(1.0, 1e-4)
        # One step without the hold would add 0.1 to the integral. Held, the
        # integral stays where it was and the loop can come back at once.
        self.assertLess(pi.integral, 0.011)
        pi.update(-1.0, 1e-4)
        self.assertAlmostEqual(pi.update(-1.0, 1e-4), -1.0, places=12)

    def test_reset_clears_the_integral(self) -> None:
        pi = PIController(kp=1.0, ki=10.0)
        pi.update(1.0, 1e-3)
        pi.reset()
        self.assertEqual(pi.integral, 0.0)


class DesignTest(unittest.TestCase):
    def test_gains_cancel_the_winding_pole(self) -> None:
        params = load_params()
        gains = CascadeGains.from_design(params, current_bandwidth_hz=1500.0)
        wc = 2.0 * math.pi * 1500.0
        self.assertAlmostEqual(gains.current_kp_v_per_a, params.inductance_phase_h * wc, places=9)
        self.assertAlmostEqual(gains.current_ki_v_per_a_s, params.resistance_phase_ohm * wc, places=6)

    def test_voltage_limit_is_the_linear_range_of_the_bridge(self) -> None:
        params = load_params()
        gains = CascadeGains.from_design(params)
        self.assertAlmostEqual(gains.voltage_limit_v, params.bus_v / math.sqrt(3.0), places=9)

    def test_the_dq_vector_is_limited_as_a_circle(self) -> None:
        d, q = limit_vector(3.0, 4.0, 2.0)
        self.assertAlmostEqual(math.hypot(d, q), 2.0, places=12)
        self.assertAlmostEqual(d / q, 3.0 / 4.0, places=12)


class CascadeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.trace = CascadeLoop().run(POSITION_STEP_RAD, 0.6, 2e-4)

    def test_the_step_settles_to_its_reference(self) -> None:
        final = self.trace[-1]
        self.assertLess(abs(final.theta_rad - POSITION_STEP_RAD), 1e-4)
        self.assertLess(abs(final.omega_rad_s), 1e-3)

    def test_overshoot_stays_under_ten_percent(self) -> None:
        peak = max(sample.theta_rad for sample in self.trace)
        self.assertLess((peak - POSITION_STEP_RAD) / POSITION_STEP_RAD, 0.10)

    def test_the_step_is_settled_inside_two_percent_by_100_ms(self) -> None:
        band = 0.02 * POSITION_STEP_RAD
        late = [s.time_s for s in self.trace if abs(s.theta_rad - POSITION_STEP_RAD) > band]
        self.assertLess(max(late, default=0.0), 0.1)

    def test_the_current_stays_in_the_q_axis(self) -> None:
        worst = max(abs(sample.id_a) for sample in self.trace)
        self.assertLess(worst, 1e-2)

    def test_the_voltage_never_exceeds_the_bridge(self) -> None:
        gains = CascadeGains.from_design(load_params())
        for sample in self.trace:
            self.assertLessEqual(math.hypot(sample.voltage_d_v, sample.voltage_q_v),
                                 gains.voltage_limit_v + 1e-9)

    def test_a_small_current_limit_holds_the_q_current(self) -> None:
        params = load_params()
        gains = CascadeGains.from_design(params)
        limited = CascadeGains(**{**gains.__dict__, "current_limit_a": 0.05})
        trace = CascadeLoop(params, limited).run(POSITION_STEP_RAD, 0.1, 2e-4)
        self.assertLessEqual(max(abs(s.iq_a) for s in trace), 0.06)
        self.assertLess(max(abs(s.iq_reference_a) for s in trace), 0.051)


class FixtureThroughTheLoopTest(unittest.TestCase):
    def test_the_loop_with_the_controller_bypassed_reproduces_the_twin(self) -> None:
        rows = read_fixture(ROOT / "data" / "twin_open_loop.csv")
        trace = CascadeLoop().run(duration_s=19.751e-3, log_every_s=250e-6,
                                  duties_of_time=probe_duties)
        self.assertEqual(len(trace), len(rows))
        worst = max(abs(sample.ia_a - row["ia_a"]) for sample, row in zip(trace, rows))
        self.assertLess(worst, 1.0e-2)
        self.assertGreater(max(abs(row["ia_a"]) for row in rows), 5.0)


if __name__ == "__main__":
    unittest.main()
