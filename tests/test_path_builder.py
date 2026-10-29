"""Parametric/orientable path designs: equivalence with the original generators,
rigid orientation about the tip, and input limits. No ROS required."""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing'))
from surface_printing import path_builder as pb  # noqa: E402
from surface_printing.column_tube_geometry import column_tube_path  # noqa: E402
from surface_printing.demo_geometry import demo_offsets  # noqa: E402
from surface_printing.lead_circle_geometry import lead_circle_offsets  # noqa: E402
from surface_printing.tube_geometry import tube_points  # noqa: E402


def spec(shape, **changes):
    value = pb.defaults(shape)
    value.update(changes)
    return value


def close(a, b, tol=1e-9):
    return len(a) == len(b) and all(math.dist(p, q) <= tol for p, q in zip(a, b))


class Designs(unittest.TestCase):
    def test_every_shape_starts_at_the_tip(self):
        for shape in pb.SHAPES:
            pts, _, info = pb.build(spec(shape, waypoints='5,0; 5,5,2'))
            self.assertEqual(pts[0], (0.0, 0.0, 0.0), shape)
            self.assertGreater(info['length_mm'], 0, shape)
            self.assertLessEqual(len(pts), pb.MAX_POINTS)

    def test_identity_matches_original_generators(self):
        tube, _, _ = pb.build(spec('tube', diameter=10, height=1, pitch=0.5, spacing=0.25))
        expected = [tuple(v * 1000 for v in p) for p in tube_points((0., 0., 0.), 10, 1, 0.5, 0.25)]
        self.assertTrue(close(tube, expected, 1e-9))
        columns, phases, _ = pb.build(spec('column_tube'))
        records, _ = column_tube_path((0., 0., 0.), 10, 10, 0.5, 3, 0.2, 0, 0.1)
        self.assertTrue(close(columns, [tuple(v * 1000 for v in r[0]) for r in records], 1e-9))
        self.assertEqual(phases[1][0], 'lead_in')
        lead, _, _ = pb.build(spec('lead_circle'))
        offsets = lead_circle_offsets(10, 2, 0.5, 0.1, -1.0, 1)
        self.assertTrue(close(lead, [(u * 1000, v * 1000, 0.0) for u, v in offsets], 1e-9))
        circle, _, _ = pb.build(spec('circle', diameter=5, spacing=0.5))
        self.assertTrue(close(circle, [(u * 1000, v * 1000, 0.0) for u, v in demo_offsets('circle', 5, 0.5)], 1e-9))

    def test_orientation_is_rigid_about_the_tip(self):
        line, _, _ = pb.build(spec('line', length=10, yaw=90))
        self.assertAlmostEqual(line[-1][0], 0, places=9)
        self.assertAlmostEqual(line[-1][1], 10, places=9)
        base, _, info = pb.build(spec('tube'))
        tilted, _, tilted_info = pb.build(spec('tube', pitch_deg=30, yaw=45, roll=10))
        self.assertAlmostEqual(info['length_mm'], tilted_info['length_mm'], places=6)
        for i in (1, 50, len(base) - 1):
            self.assertAlmostEqual(math.dist(base[0], base[i]), math.dist(tilted[0], tilted[i]), places=9)
        # Pitch tips the helix axis away from vertical: its Z extent shrinks.
        self.assertLess(tilted_info['extent_mm'][2], 10)
        self.assertGreater(tilted_info['extent_mm'][2], info['extent_mm'][2])

    def test_base_planes(self):
        _, _, info = pb.build(spec('circle', diameter=10, plane='xz'))
        self.assertAlmostEqual(info['extent_mm'][1], 0, places=9)
        self.assertAlmostEqual(info['extent_mm'][2], 10, delta=0.01)
        self.assertTrue(info['needs_downward'])
        _, _, flat = pb.build(spec('circle', diameter=10))
        self.assertFalse(flat['needs_downward'])
        _, _, upright = pb.build(spec('tube', plane='yz'))
        self.assertAlmostEqual(upright['extent_mm'][0], 1.0, places=6)  # helix axis now along +X

    def test_new_shapes_have_requested_size(self):
        _, _, info = pb.build(spec('rectangle', width=20, depth=7))
        self.assertAlmostEqual(info['length_mm'], 54, places=6)
        _, _, info = pb.build(spec('zigzag', width=10, depth=2, row_spacing=0.5))
        self.assertEqual(info['rows'], 5)
        self.assertAlmostEqual(info['length_mm'], 5 * 10 + 4 * 0.5, places=6)
        _, _, info = pb.build(spec('polygon', diameter=10, sides=6))
        self.assertAlmostEqual(info['length_mm'], 6 * 5, places=6)
        pts, _, info = pb.build(spec('arc', diameter=10, sweep_deg=180))
        self.assertAlmostEqual(info['length_mm'], math.pi * 5, delta=0.01)
        self.assertAlmostEqual(pts[-1][0], 10, places=6)
        _, _, info = pb.build(spec('circle', diameter=150, spacing=0.5))  # beyond the old 100 mm limit
        self.assertAlmostEqual(info['extent_mm'][0], 150, places=3)
        pts, _, _ = pb.build(spec('waypoints', waypoints='5,0; 5,5,2', spacing=1))
        self.assertEqual(pts[-1], (5.0, 5.0, 2.0))

    def test_invalid_designs_are_rejected(self):
        for bad in (spec('line', length=0), spec('line', length='x'), spec('polygon', sides=2.5),
                    spec('tube', pitch=2, height=1), spec('spiral', inner_diameter=10, outer_diameter=5),
                    spec('line', length=10, yaw=400), spec('circle', diameter=250, spacing=0.002), spec('rectangle', width=250, depth=1, spacing=0.001),
                    spec('waypoints', waypoints='a,b'), spec('waypoints', waypoints=''),
                    spec('rectangle', width=240, depth=240, yaw=45), dict(shape='nope')):
            with self.assertRaises(ValueError, msg=str(bad)[:80]):
                pb.build(bad)


if __name__ == '__main__':
    unittest.main()
