"""Tests for the reference plant and the open loop fixture.

Run with:
    python3 -m unittest discover -s tests -v

Standard library only, on purpose: the whole point of this repository is that a
stranger can clone it and check the numbers without installing anything.
"""

from __future__ import annotations

import dataclasses
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from model.plant import JointPlant, JointParams, load_params, phase_voltages  # noqa: E402
from replay_open_loop import read_fixture, replay  # noqa: E402

DATASHEET_KT_NM_PER_A = 0.0461
DATASHEET_MECHANICAL_TAU_S = 0.632e-3


class PlantIdentityTest(unittest.TestCase):
    def test_torque_constant_matches_the_datasheet(self) -> None:
        # The 0.011 percent gap is the flux linkage rounded to three figures in
        # the source parameter table, not a different motor.
        params = load_params()
        self.assertLess(abs(params.torque_constant_nm_per_a / DATASHEET_KT_NM_PER_A - 1.0), 2e-4)

    def test_mechanical_time_constant_matches_the_datasheet(self) -> None:
        """J R_pp / Kt^2 is the datasheet's mechanical time constant.

        R_pp is phase to phase, which is twice the per phase value the plant
        uses, so the two conventions are separated here rather than averaged.
        """
        params = load_params()
        tau = params.inertia_kg_m2 * 2.0 * params.resistance_phase_ohm / params.torque_constant_nm_per_a**2
        self.assertAlmostEqual(tau / DATASHEET_MECHANICAL_TAU_S, 1.0, places=2)


class ElectricalStepTest(unittest.TestCase):
    def _locked(self) -> tuple[JointParams, JointPlant]:
        # A large inertia is a clamped shaft for the length of this test, which
        # is what makes the current a clean first order step: no back EMF.
        params = dataclasses.replace(load_params(), inertia_kg_m2=1.0e6)
        return params, JointPlant(params)

    def test_current_rises_with_the_winding_time_constant(self) -> None:
        params, plant = self._locked()
        va, vb, vc = phase_voltages(params, 0.60, 0.45, 0.45)
        steps = int(round(params.electrical_time_constant_s / 1e-6))
        for _ in range(steps):
            plant.step(va, vb, vc)
        steady = va / params.resistance_phase_ohm
        self.assertLess(plant.state.omega_rad_s, 1e-3)
        self.assertAlmostEqual(plant.state.ia_a / (steady * (1.0 - math.exp(-1.0))), 1.0, places=2)

    def test_current_settles_at_voltage_over_resistance(self) -> None:
        params, plant = self._locked()
        va, vb, vc = phase_voltages(params, 0.60, 0.45, 0.45)
        for _ in range(20000):
            plant.step(va, vb, vc)
        steady = va / params.resistance_phase_ohm
        self.assertAlmostEqual(plant.state.ia_a / steady, 1.0, places=3)

    def test_phase_currents_sum_to_zero(self) -> None:
        params, plant = self._locked()
        va, vb, vc = phase_voltages(params, 0.52, 0.49, 0.45)
        for _ in range(5000):
            plant.step(va, vb, vc)
        total = plant.state.ia_a + plant.state.ib_a + plant.state.ic_a
        self.assertLess(abs(total), 1e-6)


class TwinReplayTest(unittest.TestCase):
    """The open loop check against TANDEM-SIM's plant, from a committed fixture."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.rows = read_fixture(ROOT / "data" / "twin_open_loop.csv")
        cls.result = replay(cls.rows)

    def test_fixture_actually_moves(self) -> None:
        # A fixture that stopped moving would make every agreement below trivial.
        self.assertGreater(max(abs(row["ia_a"]) for row in self.rows), 5.0)
        self.assertGreater(max(abs(row["omega_rad_s"]) for row in self.rows), 100.0)

    def test_phase_current_matches_the_twin(self) -> None:
        # The residual is the fixture's three decimal duties against the twin's
        # single precision ones, so the bar is a value that a real model
        # difference would never pass.
        self.assertLess(self.result["peak_ia_a"], 1.5e-4)
        self.assertLess(self.result["rms_ia_a"], 5.0e-5)

    def test_speed_matches_the_twin(self) -> None:
        self.assertLess(self.result["peak_omega_rad_s"], 5.0e-3)
        self.assertLess(self.result["peak_theta_rad"], 1.0e-5)


if __name__ == "__main__":
    unittest.main()
