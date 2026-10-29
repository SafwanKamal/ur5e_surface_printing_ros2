"""Adjustable target-speed band: validation, live measurement and GUI argv."""
from pathlib import Path
import sys
from types import SimpleNamespace as S
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing'))
sys.path.insert(0, str(ROOT / 'src/surface_printing_gui'))
from surface_printing.constant_speed import TOLERANCE, validate_tolerance  # noqa: E402
from surface_printing.speed_tracking import SpeedTracker  # noqa: E402
from surface_printing_gui.commands import plan  # noqa: E402


class Line:
    def position(self, q):
        import numpy as np
        return np.array([q[0], 0., 0.])


def joints(t, x):
    sec = int(t)
    return S(name=['j'], position=[x], header=S(stamp=S(sec=sec, nanosec=round((t - sec) * 1e9))))


class SpeedTolerance(unittest.TestCase):
    def test_bounds(self):
        self.assertEqual(TOLERANCE, 0.05)
        self.assertEqual(validate_tolerance(0.1), 0.1)
        for bad in (0, 0.001, 0.6, float('nan')):
            with self.assertRaises(ValueError):
                validate_tolerance(bad)

    def test_band_width_changes_measured_coverage(self):
        # Motion at 1.08 mm/s against a 1.0 mm/s target: outside ±5%, inside ±10%.
        reports = []
        for tolerance in (0.05, 0.10):
            tracker = SpeedTracker(Line(), ['j'], 1.2, 1.0, 30.0, window_sec=.1, tolerance=tolerance)
            for i in range(101):
                tracker.update(joints(100 + i * .1, i * .000108))
            reports.append(tracker.report()['measured_coverage'])
        self.assertAlmostEqual(reports[0], 0.0)
        self.assertAlmostEqual(reports[1], 1.0)

    def test_gui_passes_percent_to_planner(self):
        with tempfile.TemporaryDirectory() as folder:
            csv = Path(folder) / 'p.csv'
            csv.write_text('x')
            argv = plan(csv, Path(folder) / 'plan.yaml', 0, 2, .01, .01, .001, 1.5, 12.5)
            self.assertIn('speed_tolerance_percent:=12.5', argv)
            self.assertIn('average_cartesian_speed_mm_s:=1.5', argv)
            self.assertNotIn('speed_tolerance_percent', ' '.join(
                plan(csv, Path(folder) / 'plan.yaml', 0, 2, .01, .01, .001)))
            for bad in (0.1, 60, 'x'):
                with self.assertRaises(ValueError):
                    plan(csv, Path(folder) / 'plan.yaml', 0, 2, .01, .01, .001, None, bad)


if __name__ == '__main__':
    unittest.main()
