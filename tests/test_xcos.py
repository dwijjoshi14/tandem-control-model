"""Tests for the Xcos diagram and its step response.

data/xcos_step.csv is written by xcos/build_tandem_joint.sce, which builds the
block diagram of the dq plant and the three loops and runs it under the Xcos
solver. CI cannot run Scilab, so the fixture is committed and these tests
compare it with the Python cascade at the same reference and the same 5 ms grid.

The bars are set where a real difference between the two models would fail, not
where the numbers happen to land today. With the day 4 delay and feed forward in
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
from model.control import delay_from_params  # noqa: E402
from model.plant import load_params  # noqa: E402

BUILD_SCRIPT = ROOT / "xcos" / "build_tandem_joint.sce"
DIAGRAM = ROOT / "xcos" / "tandem_joint.sod"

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
