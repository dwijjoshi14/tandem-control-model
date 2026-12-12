"""The committed figure, checked as output and not as a drawing.

docs/figures/step_response.svg is written by tools/make_figures.py, which runs the
model and draws what it gets. CI regenerates it and fails if the file in the
commit differs, so these tests only have to say that the file is there, that it
is the figure it claims to be, and that it carries its own warning.

Nothing here is a measurement of a motor, and the figure says so on its face.
"""

from __future__ import annotations

import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIGURE = ROOT / "docs" / "figures" / "step_response.svg"

PANEL_TITLES = (
    "position (rad) against time",
    "what the delay costs: time to settle",
    "which loop turns: current bandwidth at 3 windows",
)


class FigureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.text = FIGURE.read_text(encoding="utf-8")

    def test_the_figure_is_committed_and_it_is_an_svg(self) -> None:
        self.assertTrue(FIGURE.exists(), "docs/figures/step_response.svg is missing")
        self.assertGreater(FIGURE.stat().st_size, 20_000)
        self.assertTrue(self.text.startswith("<svg"), "not an SVG")

    def test_it_has_the_three_panels(self) -> None:
        for title in PANEL_TITLES:
            self.assertIn(title, self.text)

    def test_it_names_both_gain_sets(self) -> None:
        self.assertIn("design gains", self.text)
        self.assertIn("twin gains", self.text)

    def test_it_says_it_is_not_a_measurement(self) -> None:
        self.assertIn("not a measurement of a motor", self.text)

    def test_it_is_not_a_screenshot(self) -> None:
        """Vector output from the script, so every line is a path or a shape."""
        self.assertNotIn("base64", self.text)
        self.assertNotIn("<image", self.text)


if __name__ == "__main__":
    unittest.main()
