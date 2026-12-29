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

from model.control import (TRANSPORT_DELAY_S, CascadeGains, CascadeLoop, PIController,  # noqa: E402
                           TWIN_CURRENT_KP_V_PER_A, TWIN_CURRENT_KI_V_PER_A_S,
                           TWIN_POSITION_KP_PER_S, TWIN_VELOCITY_KI_A_PER_RAD,
                           TWIN_VELOCITY_KP_A_PER_RAD_S, TransportDelay,
                           back_emf_feed_forward, delay_from_params)
from model.dq_plant import DqAveragePlant  # noqa: E402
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
        """The clamp is on the reference, and that is what this pins.

        The current itself can pass the clamp for a few hundred microseconds: it
        is a current in an inductor with a 50 us delayed voltage behind it and
        the feed forward acting on a speed that changed. Measured peak here is
        0.0603 A against the 0.05 A reference, 20.6 percent, so the bar is 0.07.
        A limiter that had stopped working would not land near 0.06.
        """
        params = load_params()
        gains = CascadeGains.from_design(params)
        limited = CascadeGains(**{**gains.__dict__, "current_limit_a": 0.05})
        trace = CascadeLoop(params, limited).run(POSITION_STEP_RAD, 0.1, 2e-4)
        self.assertLessEqual(max(abs(s.iq_reference_a) for s in trace), 0.0501)
        self.assertLessEqual(max(abs(s.iq_a) for s in trace), 0.07)


class TransportDelayTest(unittest.TestCase):
    """The block from current loop output to plant input."""

    def test_one_window_holds_the_command_for_one_tick(self) -> None:
        delay = TransportDelay(1)
        self.assertEqual(delay.step(1.0, 2.0), (0.0, 0.0))
        self.assertEqual(delay.step(3.0, 4.0), (1.0, 2.0))
        self.assertEqual(delay.step(5.0, 6.0), (3.0, 4.0))

    def test_two_windows_hold_it_for_two_ticks(self) -> None:
        delay = TransportDelay(2)
        delay.step(1.0, 2.0)
        self.assertEqual(delay.step(3.0, 4.0), (0.0, 0.0))
        self.assertEqual(delay.step(5.0, 6.0), (1.0, 2.0))

    def test_zero_windows_is_transparent(self) -> None:
        delay = TransportDelay(0)
        self.assertEqual(delay.step(1.0, 2.0), (1.0, 2.0))

    def test_a_partial_window_is_refused(self) -> None:
        with self.assertRaises(ValueError):
            CascadeLoop(transport_delay_s=7e-5)

    def test_the_default_is_the_value_in_the_parameter_set(self) -> None:
        self.assertAlmostEqual(TRANSPORT_DELAY_S, delay_from_params(), delta=1e-12)

    def test_the_loop_carries_one_window_by_default(self) -> None:
        loop = CascadeLoop()
        self.assertEqual(loop.delay.windows, 1)
        self.assertTrue(loop.feed_forward)


class FeedForwardTest(unittest.TestCase):
    """The three terms the firmware adds, and what they buy."""

    def test_the_terms_are_the_negatives_of_the_plant_coupling(self) -> None:
        params = load_params()
        vd, vq = back_emf_feed_forward(params, 100.0, 0.0, 0.0)
        self.assertEqual(vd, 0.0)
        self.assertAlmostEqual(vq, params.pole_pairs * 100.0 * params.flux_linkage_wb, places=12)
        vd, _ = back_emf_feed_forward(params, 100.0, 0.0, 1.0)
        self.assertAlmostEqual(vd, -params.pole_pairs * 100.0 * params.inductance_phase_h, places=12)

    def test_feed_forward_holds_the_current_against_the_back_emf(self) -> None:
        """One millisecond of plant with and without the voltage term.

        Without it the q current falls like we lambda / L, which is 6000 A/s at
        50 rad/s. With it only the resistive drop is left, 0.88 ms of time
        constant, so the drift is a fraction of the free one.
        """
        params = load_params()

        def drift(feed_forward: bool) -> float:
            plant = DqAveragePlant(params)
            plant.state.iq_a = 1.0
            plant.state.omega_rad_s = 50.0
            if feed_forward:
                vd, vq = back_emf_feed_forward(params, plant.state.omega_rad_s,
                                              plant.state.id_a, plant.state.iq_a)
            else:
                vd, vq = 0.0, 0.0
            for _ in range(100):
                plant.step(vd, vq, 1e-6)
            return 1.0 - plant.state.iq_a

        self.assertGreater(drift(False), 0.5)
        self.assertLess(abs(drift(True)), 0.25 * abs(drift(False)))

    def test_feed_forward_cuts_the_d_axis_current_in_the_step(self) -> None:
        params = load_params()
        without = CascadeLoop(params, feed_forward=False).run(POSITION_STEP_RAD, 0.1, 2e-4)
        with_ff = CascadeLoop(params, feed_forward=True).run(POSITION_STEP_RAD, 0.1, 2e-4)
        self.assertLess(max(abs(s.id_a) for s in with_ff),
                        0.6 * max(abs(s.id_a) for s in without))


class TwinGainsTest(unittest.TestCase):
    """The twin's own gains, transplanted onto the same plant."""

    def test_the_gains_are_the_firmware_numbers(self) -> None:
        gains = CascadeGains.from_twin(load_params())
        self.assertAlmostEqual(gains.current_kp_v_per_a, TWIN_CURRENT_KP_V_PER_A, places=12)
        self.assertAlmostEqual(gains.current_ki_v_per_a_s, TWIN_CURRENT_KI_V_PER_A_S, places=9)
        self.assertAlmostEqual(gains.velocity_kp_a_per_rad_s, TWIN_VELOCITY_KP_A_PER_RAD_S, places=12)
        self.assertAlmostEqual(gains.velocity_ki_a_per_rad, TWIN_VELOCITY_KI_A_PER_RAD, places=12)
        self.assertAlmostEqual(gains.position_kp_1_per_s, TWIN_POSITION_KP_PER_S, places=12)

    def test_the_twin_gains_settle_the_same_step(self) -> None:
        loop = CascadeLoop(gains=CascadeGains.from_twin(load_params()))
        trace = loop.run(POSITION_STEP_RAD, 0.6, 2e-4)
        self.assertLess(abs(trace[-1].theta_rad - POSITION_STEP_RAD), 1e-5)
        peak = max(sample.theta_rad for sample in trace)
        self.assertLess((peak - POSITION_STEP_RAD) / POSITION_STEP_RAD, 0.02)


class DelayMarginTest(unittest.TestCase):
    """Stage 5: the delay margin belongs to the current loop, not to the plant.

    Stage 4 found the cascade holding to 2 windows and failing at 3. Its note
    blamed the current loop and printed the delay's phase lag as 0.14 rad, which
    is out by a factor of ten. These tests pin the arithmetic and then check the
    claim the arithmetic makes: at the same 150 us of delay, the loop settles
    with a slower current loop and does not with a faster one.
    """

    DURATION_S = 0.6
    HOLD_S = 0.1

    @classmethod
    def _settles(cls, trace: list) -> bool:
        band = 0.02 * POSITION_STEP_RAD
        outside = [s.time_s for s in trace if abs(s.theta_rad - POSITION_STEP_RAD) > band]
        settled = max(outside) if outside else 0.0
        return settled <= cls.DURATION_S - cls.HOLD_S

    def test_the_delay_phase_at_three_windows_is_what_the_current_loop_cannot_take(self) -> None:
        design_lag_deg = math.degrees(2.0 * math.pi * 1500.0 * 3 * TRANSPORT_DELAY_S)
        twin_lag_deg = math.degrees(2.0 * math.pi * 1000.0 * 3 * TRANSPORT_DELAY_S)
        self.assertAlmostEqual(design_lag_deg, 81.0, delta=0.5)
        self.assertAlmostEqual(twin_lag_deg, 54.0, delta=0.5)
        # The plant takes 90 degrees at the crossover of a loop built as wc/s, so
        # 81 of them leaves 9 and 54 leaves 36.
        self.assertAlmostEqual(90.0 - design_lag_deg, 9.0, delta=0.5)

    def test_a_slower_current_loop_holds_at_three_windows(self) -> None:
        params = load_params()
        slow = CascadeLoop(params, CascadeGains.from_design(params, current_bandwidth_hz=1200.0),
                           transport_delay_s=3 * TRANSPORT_DELAY_S)
        fast = CascadeLoop(params, CascadeGains.from_design(params, current_bandwidth_hz=1500.0),
                           transport_delay_s=3 * TRANSPORT_DELAY_S)
        self.assertTrue(self._settles(slow.run(POSITION_STEP_RAD, self.DURATION_S, 2e-4)))
        self.assertFalse(self._settles(fast.run(POSITION_STEP_RAD, self.DURATION_S, 2e-4)))

    def test_the_twin_gains_hold_one_more_window_than_the_design_gains(self) -> None:
        params = load_params()
        twin = CascadeGains.from_twin(params)
        four = CascadeLoop(params, twin, transport_delay_s=4 * TRANSPORT_DELAY_S)
        five = CascadeLoop(params, twin, transport_delay_s=5 * TRANSPORT_DELAY_S)
        self.assertTrue(self._settles(four.run(POSITION_STEP_RAD, self.DURATION_S, 2e-4)))
        self.assertFalse(self._settles(five.run(POSITION_STEP_RAD, self.DURATION_S, 2e-4)))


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
