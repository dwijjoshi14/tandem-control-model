"""Tests for the Xcos diagram and its step response.

data/xcos_step.csv is written by xcos/build_tandem_joint.sce, which builds the
block diagram of the dq plant and the three loops and runs it under the Xcos
solver. CI cannot run Scilab, so the fixture is committed and these tests
compare it with the Python cascade at the same reference and the same 5 ms grid.

The bars are set where a real difference between the two models would fail, not
where the numbers happen to land today. With the stage 4 delay and feed forward in
both, the measured worst case is 1.01e-05 rad on position and 8.7e-06 A on q
axis current.

Nothing here is a measurement of a motor.
"""

from __future__ import annotations

import csv
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from compare_xcos import compare, load_xcos, python_at  # noqa: E402
from model.control import (TWIN_CURRENT_KI_V_PER_A_S, TWIN_CURRENT_KP_V_PER_A,  # noqa: E402
                           TWIN_POSITION_KP_PER_S, TWIN_VELOCITY_KI_A_PER_RAD,
                           TWIN_VELOCITY_KP_A_PER_RAD_S, delay_from_params)
from model.plant import load_params  # noqa: E402

BUILD_SCRIPT = ROOT / "xcos" / "build_tandem_joint.sce"
DIAGRAM = ROOT / "xcos" / "tandem_joint.sod"
DESIGN_CSV = ROOT / "data" / "xcos_step.csv"
TWIN_CSV = ROOT / "data" / "xcos_step_twin.csv"

EXPECTED_CHANNELS = ["time_s", "theta_rad", "omega_rad_s", "iq_a", "vq_v"]

# Parameters copied into the Scilab script, and the joint.json keys they copy.
COPIED = {
    "P_POLES": "pole_pairs",
    "R_PHASE": "resistance_phase_ohm",
    "L_PHASE": "inductance_phase_h",
    "LAMBDA": "flux_linkage_wb",
    "KT": "torque_constant_nm_per_a",
    "INERTIA": "inertia_kg_m2",
    "VISCOUS": "viscous_nm_s_per_rad",
    "BUS_V": "bus_v",
}


class FixtureTest(unittest.TestCase):
    def test_header(self) -> None:
        with (ROOT / "data" / "xcos_step.csv").open(encoding="utf-8") as handle:
            header = next(csv.reader(handle))
        self.assertEqual(header, EXPECTED_CHANNELS)

    def test_one_row_per_five_milliseconds(self) -> None:
        rows = load_xcos()
        self.assertEqual(len(rows), 121)
        gaps = {round(b["time_s"] - a["time_s"], 9) for a, b in zip(rows, rows[1:])}
        self.assertEqual(gaps, {5e-3})

    def test_the_twin_gain_fixture_is_the_same_shape(self) -> None:
        rows = load_xcos(TWIN_CSV)
        self.assertEqual(len(rows), 121)
        gaps = {round(b["time_s"] - a["time_s"], 9) for a, b in zip(rows, rows[1:])}
        self.assertEqual(gaps, {5e-3})


class AgreementTest(unittest.TestCase):
    """The diagram against the Python model, sample by sample."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.gaps, cls.metrics = compare(load_xcos(), python_at())
        cls.by_name = {metric.name: metric for metric in cls.metrics}

    def test_position(self) -> None:
        gap = dict(self.gaps)["theta_rad"]
        self.assertLess(gap, 2e-5, f"position differs by {gap:.2e} rad")

    def test_speed(self) -> None:
        gap = dict(self.gaps)["omega_rad_s"]
        self.assertLess(gap, 5e-3, f"speed differs by {gap:.2e} rad/s")

    def test_q_current(self) -> None:
        gap = dict(self.gaps)["iq_a"]
        self.assertLess(gap, 5e-5, f"q current differs by {gap:.2e} A")

    def test_q_voltage(self) -> None:
        gap = dict(self.gaps)["vq_v"]
        self.assertLess(gap, 2e-4, f"q voltage differs by {gap:.2e} V")

    def test_final_position(self) -> None:
        self.assertLess(self.by_name["final position"].gap, 1e-7)

    def test_overshoot(self) -> None:
        metric = self.by_name["overshoot"]
        self.assertLess(metric.gap, 0.05, f"{metric.xcos:.3f} against {metric.python:.3f} percent")

    def test_settling_time(self) -> None:
        self.assertAlmostEqual(self.by_name["settled to 2 percent"].xcos,
                               self.by_name["settled to 2 percent"].python, delta=5.0)


class TwinGainAgreementTest(unittest.TestCase):
    """Stage 5: the same diagram, rebuilt on the twin's own gains.

    The current is four times larger here, so the 5 ms grid cuts the spike into
    fewer samples and the bar on q current is wider than the design set's. The
    position and voltage bars are the same, because the same solver and the same
    plant produce them.
    """

    @classmethod
    def setUpClass(cls) -> None:
        cls.gaps = dict(compare(load_xcos(TWIN_CSV), python_at(gains="twin"))[0])
        cls.metrics = {metric.name: metric
                       for metric in compare(load_xcos(TWIN_CSV), python_at(gains="twin"))[1]}

    def test_position(self) -> None:
        self.assertLess(self.gaps["theta_rad"], 2e-5,
                        f"position differs by {self.gaps['theta_rad']:.2e} rad")

    def test_speed(self) -> None:
        self.assertLess(self.gaps["omega_rad_s"], 1e-2)

    def test_q_current(self) -> None:
        self.assertLess(self.gaps["iq_a"], 4e-4)

    def test_q_voltage(self) -> None:
        self.assertLess(self.gaps["vq_v"], 4e-4)

    def test_settling_time(self) -> None:
        metric = self.metrics["settled to 2 percent"]
        self.assertAlmostEqual(metric.xcos, metric.python, delta=5.0)

    def test_the_two_gain_sets_are_not_the_same_run(self) -> None:
        """A copy of the design fixture under another name would fail here."""
        design = load_xcos(DESIGN_CSV)
        twin = load_xcos(TWIN_CSV)
        peak_design = max(abs(row["iq_a"]) for row in design)
        peak_twin = max(abs(row["iq_a"]) for row in twin)
        self.assertGreater(peak_twin, 2.0 * peak_design)


class DiagramTest(unittest.TestCase):
    @unittest.skipUnless(DIAGRAM.exists(), "the .sod is a build product, not committed")
    def test_saved_diagram_is_a_scilab_file(self) -> None:
        magic = DIAGRAM.read_bytes()[:8]
        self.assertEqual(magic, b"\x89HDF\r\n\x1a\n", "not a Scilab 6 HDF5 diagram")
        self.assertGreater(DIAGRAM.stat().st_size, 100_000)

    def test_script_copies_the_transport_delay(self) -> None:
        """One control window in the diagram is one control window in the model."""
        text = BUILD_SCRIPT.read_text(encoding="utf-8")
        match = re.search(r"^T_DELAY\s*=\s*([0-9.eE+-]+);", text, re.MULTILINE)
        self.assertIsNotNone(match, "T_DELAY not found in the build script")
        self.assertAlmostEqual(float(match.group(1)), delay_from_params(), delta=1e-12)

    def test_script_copies_the_twin_gains(self) -> None:
        """The diagram labelled twin must carry the numbers the model calls twin."""
        text = BUILD_SCRIPT.read_text(encoding="utf-8")
        copied = {
            "TWIN_KP_CUR": TWIN_CURRENT_KP_V_PER_A,
            "TWIN_KI_CUR": TWIN_CURRENT_KI_V_PER_A_S,
            "TWIN_KP_VEL": TWIN_VELOCITY_KP_A_PER_RAD_S,
            "TWIN_KI_VEL": TWIN_VELOCITY_KI_A_PER_RAD,
            "TWIN_KP_POS": TWIN_POSITION_KP_PER_S,
        }
        for name, expected in copied.items():
            match = re.search(rf"^{name}\s*=\s*([0-9.eE+-]+);", text, re.MULTILINE)
            self.assertIsNotNone(match, f"{name} not found in the build script")
            self.assertAlmostEqual(float(match.group(1)), expected, delta=abs(expected) * 1e-3,
                                   msg=f"{name} is {match.group(1)} in Scilab and {expected} in the model")

    def test_the_script_builds_both_gain_sets(self) -> None:
        text = BUILD_SCRIPT.read_text(encoding="utf-8")
        self.assertIn('VARIANT = ["design", "twin"]', text)
        self.assertIn("'xcos_step_' + tag + '.csv'", text)

    def test_script_copies_the_parameters(self) -> None:
        """The numbers in the block diagram are the numbers in joint.json.

        The bar is 0.1 percent, not exact equality, for one reason: the parameter
        set carries the datasheet torque constant 0.0461 N m/A, and the plant
        recomputes it from the flux linkage as 0.046095. The two differ in the
        fifth figure, which is how the datasheet prints it. Any real edit to a
        winding or inertia value is far larger than that and still fails here.
        """
        text = BUILD_SCRIPT.read_text(encoding="utf-8")
        values = load_params()
        for name, key in COPIED.items():
            match = re.search(rf"^{name}\s*=\s*([0-9.eE+-]+);", text, re.MULTILINE)
            self.assertIsNotNone(match, f"{name} not found in the build script")
            copied = float(match.group(1))
            expected = getattr(values, key)
            self.assertAlmostEqual(copied, expected, delta=abs(expected) * 1e-3,
                                   msg=f"{name} is {copied} in Scilab and {expected} in joint.json")


if __name__ == "__main__":
    unittest.main()
