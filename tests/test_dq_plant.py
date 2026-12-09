"""Tests for the dq average plant: the same motor in the rotor frame.

Run with:
    python3 -m unittest discover -s tests -v

The interesting test is the last one. The dq plant and the phase plant cannot
give identical numbers at a 1 us step, because the dq plant holds the rotor
frame still for one step and the phase plant lets the rotor turn. That is a
discretisation, not a model difference, and a discretisation has to shrink when
the step shrinks. The test fails if it does not.
"""

from __future__ import annotations

import dataclasses
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from model.dq_plant import DqAveragePlant  # noqa: E402
from model.plant import JointPlant, load_params, phase_voltages  # noqa: E402
from replay_dq import replay  # noqa: E402
from replay_open_loop import read_fixture  # noqa: E402


class DqAgainstTwinTest(unittest.TestCase):
    """The fixture is the twin's own phase plant at its own numbers."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.rows = read_fixture(ROOT / "data" / "twin_open_loop.csv")
        cls.result = replay(cls.rows, dt=1e-6)

    def test_fixture_actually_moves(self) -> None:
        self.assertGreater(max(abs(row["ia_a"]) for row in self.rows), 5.0)

    def test_phase_currents_match_the_twin(self) -> None:
        # 0.15 percent of the 6.6 A peak. Wider than the phase plant's 7 ppm
        # bar on purpose: see the class below for why, and for the test that
        # shows the residual is the step and not the physics.
        self.assertLess(self.result["peak_ia_a"], 1.0e-2)
        self.assertLess(self.result["rms_ia_a"], 3.0e-3)
        self.assertLess(self.result["peak_ib_a"], 1.0e-2)

    def test_speed_and_angle_match_the_twin(self) -> None:
        self.assertLess(self.result["peak_omega_rad_s"], 2.5e-1)
        self.assertLess(self.result["peak_theta_rad"], 3.0e-4)

    def test_the_residual_is_the_step_and_not_the_model(self) -> None:
        """Four times the resolution, at least three times less gap.

        A first order difference divides by four. What is measured is the dq
        plant against the phase plant at the same step, so both sides use one
        1 us Euler and the only difference left is the frozen frame.
        """
        coarse = replay(self.rows[:40], dt=1e-6)
        fine = replay(self.rows[:40], dt=2.5e-7)
        self.assertGreater(coarse["frame_gap_ia_a"], 1e-4)
        self.assertLess(fine["frame_gap_ia_a"], 0.35 * coarse["frame_gap_ia_a"])


class DqAgainstPhasePlantTest(unittest.TestCase):
    def test_locked_rotor_gives_the_same_answer(self) -> None:
        """With the shaft clamped there is no rotation, so there is no gap."""
        params = dataclasses.replace(load_params(), inertia_kg_m2=1.0e9)
        phase = JointPlant(params)
        dq = DqAveragePlant(params)
        # A vector on the beta axis, so the rotor at zero angle gets a q axis
        # voltage. A vector on the alpha axis would put everything in d.
        va, vb, vc = phase_voltages(params, 0.45, 0.60, 0.40)
        for _ in range(2000):
            phase.step(va, vb, vc)
            dq.step_duties(0.45, 0.60, 0.40)
        self.assertLess(abs(dq.state.omega_rad_s), 1e-12)
        ia, ib, ic = dq.phase_currents()
        self.assertAlmostEqual(phase.state.ia_a / ia, 1.0, delta=1e-9)
        self.assertAlmostEqual(phase.state.ib_a / ib, 1.0, delta=1e-9)
        self.assertAlmostEqual(phase.state.ic_a / ic, 1.0, delta=1e-9)

    def test_torque_is_the_torque_constant_times_q_current(self) -> None:
        params = load_params()
        plant = DqAveragePlant(params)
        plant.step(0.0, 1.0)
        self.assertAlmostEqual(plant.state.torque_nm / (params.torque_constant_nm_per_a * plant.state.iq_a),
                               1.0, places=12)


if __name__ == "__main__":
    unittest.main()
