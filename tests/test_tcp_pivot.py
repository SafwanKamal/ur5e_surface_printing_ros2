"""Pivot TCP measurement: least-squares tip, residuals, needle direction and tool-file mapping."""
import math
from pathlib import Path
import random
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing_gui'))
sys.path.insert(0, str(ROOT / 'src/ur5e_toolheads'))
from surface_printing_gui import tcp_calibration as pv  # noqa: E402
from surface_printing_gui import tool_config as tc  # noqa: E402

ECHO = """At time 1795998034.243132313
- Translation: [0.491900, 0.133300, 0.487900]
- Rotation: in Quaternion (xyzw) [-0.707107, 0.707107, 0.000000, -0.000000]
- Rotation: in RPY (radian) [3.141593, -0.000000, -1.570796]
"""


def quat_from_axis(axis, deg):
    n = math.sqrt(sum(v * v for v in axis))
    s = math.sin(math.radians(deg) / 2)
    return tuple(v / n * s for v in axis) + (math.cos(math.radians(deg) / 2),)


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


DOWN = (-0.707107, 0.707107, 0.0, 0.0)  # mock start orientation of tool0


def pivot_poses(tip, point, tilts, noise_mm=0.0, seed=1):
    rng = random.Random(seed)
    poses = []
    for axis, deg in tilts:
        q = pv.normalise(qmul(quat_from_axis(axis, deg), DOWN))
        r = pv.quat_matrix(q)
        p = [c - v + rng.gauss(0, noise_mm / 1000.0) for c, v in zip(point, pv.apply(r, tip))]
        poses.append((tuple(p), q))
    return poses


TILTS = [((1, 0, 0), 0), ((1, 0, 0), 25), ((0, 1, 0), 25), ((1, 1, 0), -30), ((0, 0, 1), 40), ((1, -1, 0), 20)]


class PivotSolve(unittest.TestCase):
    def test_exact_recovery(self):
        tip, point = (0.0968, -0.002, 0.108), (0.49, 0.04, 0.19)
        r = pv.solve_pivot(pivot_poses(tip, point, TILTS))
        for a, b in zip(r['tip_tool0_m'], tip):
            self.assertAlmostEqual(a, b, places=9)
        for a, b in zip(r['point_world_m'], point):
            self.assertAlmostEqual(a, b, places=9)
        self.assertLess(r['rms_mm'], 1e-6)
        self.assertGreaterEqual(r['spread_deg'], 40)
        self.assertEqual(pv.quality(r), (True, []))

    def test_noise_is_averaged_and_reported(self):
        tip, point = (0.0968, -0.002, 0.108), (0.49, 0.04, 0.19)
        r = pv.solve_pivot(pivot_poses(tip, point, TILTS, noise_mm=0.2, seed=4))
        self.assertLess(math.dist(r['tip_tool0_m'], tip) * 1000, 1.0)
        self.assertGreater(r['rms_mm'], 0.02)
        self.assertLess(r['rms_mm'], 0.5)

    def test_quality_gates(self):
        tip, point = (0.0, 0.0, 0.1), (0.5, 0.0, 0.2)
        few = pv.solve_pivot(pivot_poses(tip, point, TILTS[:3]))
        ok, problems = pv.quality(few)
        self.assertFalse(ok)
        self.assertIn('at least 4', problems[0])
        small = [((1, 0, 0), 0), ((1, 0, 0), 5), ((0, 1, 0), 5), ((1, 1, 0), 6)]
        ok, problems = pv.quality(pv.solve_pivot(pivot_poses(tip, point, small)))
        self.assertFalse(ok)
        self.assertTrue(any('Tilt the needle more' in p for p in problems))
        bad = pivot_poses(tip, point, TILTS)
        bad[2] = ((bad[2][0][0] + 0.01, bad[2][0][1], bad[2][0][2]), bad[2][1])  # tip slipped 10 mm
        ok, problems = pv.quality(pv.solve_pivot(bad))
        self.assertFalse(ok)
        self.assertTrue(any('Residual' in p for p in problems))

    def test_degenerate_poses(self):
        same = pivot_poses((0, 0, 0.1), (0.5, 0, 0.2), [((1, 0, 0), 0)] * 3)
        with self.assertRaises(ValueError):
            pv.solve_pivot(same)
        with self.assertRaises(ValueError):
            pv.solve_pivot(same[:2])

    def test_parse_tf2_echo(self):
        pose = pv.parse_pose(ECHO.splitlines() + ['[INFO] interrupted'])
        self.assertEqual(pose[0], (0.4919, 0.1333, 0.4879))
        self.assertAlmostEqual(pose[1][0], -0.70710678, places=6)
        self.assertIsNone(pv.parse_pose(['Waiting for transform world -> tool0']))
        self.assertIsNone(pv.parse_pose(['- Translation: [1, 2, 3]']))  # rotation missing
        two = ECHO.splitlines() * 2
        self.assertTrue(pv.steady(pv.parse_samples(two)))
        self.assertFalse(pv.steady(pv.parse_samples(ECHO.splitlines())))  # one sample is not enough
        moved = two + [l.replace('0.491900', '0.492900') for l in ECHO.splitlines()]
        self.assertFalse(pv.steady(pv.parse_samples(moved)))

    def test_rpy_round_trip(self):
        for rpy in ([0.1, -0.2, 0.3], [1.2, 0.4, -2.0], [0, 0, 0]):
            back = pv.matrix_rpy(pv.rpy_matrix(rpy))
            self.assertLess(pv.rotation_angle_deg(pv.rpy_matrix(rpy), pv.rpy_matrix(back)), 1e-7)


class ToolFileMapping(unittest.TestCase):
    def config(self):
        return yaml.safe_load((ROOT / tc.TOOL_FILE).read_text())

    def test_tcp_xyz_round_trip(self):
        config = self.config()
        tip = tc.tip_in_tool0(config)
        xyz = pv.tool0_to_tcp_xyz(config, tip)
        for a, b in zip(xyz, config['tcp_xyz']):
            self.assertAlmostEqual(a, b, places=9)
        moved = [tip[0] + 0.001, tip[1], tip[2] - 0.09]
        self.assertLess(math.dist(tc.tip_in_tool0(config, pv.tool0_to_tcp_xyz(config, moved)), moved), 1e-12)

    def test_proposal_and_needle_axis(self):
        config = self.config()
        current = tc.tip_in_tool0(config)
        true_tip = [current[0] + 0.0005, current[1] - 0.0003, current[2] - 0.19]
        r = pv.solve_pivot(pivot_poses(true_tip, (0.49, 0.04, 0.19), TILTS))
        # Needle pointed straight down while tool0 is tilted 3 degrees: the axis differs by 3 degrees.
        q_vertical = pv.normalise(qmul(quat_from_axis((1, 0, 0), 3), DOWN))
        prop = pv.proposal(config, r, pv.needle_axis_tool0(q_vertical))
        self.assertAlmostEqual(prop['shift_mm'][2], -190.0, places=5)
        self.assertAlmostEqual(prop['axis_change_deg'], 3.0, places=4)
        new_z = [row[2] for row in pv.tcp_rotation_tool0(config, prop['tcp_rpy_with_axis'])]
        axis = pv.needle_axis_tool0(q_vertical)
        self.assertAlmostEqual(sum(a * b for a, b in zip(new_z, axis)), 1.0, places=9)
        no_axis = pv.proposal(config, r)
        self.assertIsNone(no_axis['axis_change_deg'])
        self.assertNotIn('tcp_rpy_with_axis', no_axis)

    def test_apply_writes_file_uncalibrated_with_backup(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            tool = d / tc.TOOL_FILE
            tool.parent.mkdir(parents=True)
            shutil.copy(ROOT / tc.TOOL_FILE, tool)
            config = tc.load(d)
            current = tc.tip_in_tool0(config)
            tip = [current[0] + 0.001, current[1], current[2] - 0.010]
            r = pv.solve_pivot(pivot_poses(tip, (0.5, 0.0, 0.2), TILTS))
            with patch.object(tc, 'BACKUP_DIR', d / 'backups'):
                backup = pv.apply_measured(d, pv.proposal(config, r))
                self.assertTrue(backup.is_file())
                written = tc.load(d)
                self.assertFalse(written['calibrated'])
                self.assertLess(math.dist(tc.tip_in_tool0(written), tip), 1e-9)
                self.assertEqual(written['tcp_rpy'], config['tcp_rpy'])
                far = pv.proposal(config, pv.solve_pivot(pivot_poses([0.2, 0.2, 0.4], (0.5, 0, 0.2), TILTS)))
                with self.assertRaises(ValueError):
                    pv.apply_measured(d, far)
                with self.assertRaises(ValueError):
                    pv.apply_measured(d, pv.proposal(config, r), use_axis=True)


if __name__ == '__main__':
    unittest.main()
