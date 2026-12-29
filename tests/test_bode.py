import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

from make_bode import crossover, open_loop  # noqa: E402
from model.control import CascadeGains  # noqa: E402
from model.plant import load_params  # noqa: E402


class TestCurrentLoopBode(unittest.TestCase):
    def test_crossovers_and_margins_match_the_design_notes(self):
        params = load_params()
        f_design, m_design = crossover(params, CascadeGains.from_design(params))
        f_twin, m_twin = crossover(params, CascadeGains.from_twin(params))
        # Design bandwidth is set to 1.5 kHz in from_design; the twin gains
        # cross near kp/L = 1.0 kHz. The 50 us delay leaves roughly 63 and
        # 72 degrees, as the README delay table says.
        self.assertAlmostEqual(f_design, 1500.0, delta=15.0)
        self.assertAlmostEqual(f_twin, 1000.0, delta=15.0)
        self.assertAlmostEqual(m_design, 63.0, delta=1.5)
        self.assertAlmostEqual(m_twin, 72.0, delta=1.5)
        # At crossover the magnitude is 1 by construction.
        self.assertAlmostEqual(
            abs(open_loop(params, CascadeGains.from_design(params), f_design)), 1.0, places=3)


if __name__ == "__main__":
    unittest.main()
