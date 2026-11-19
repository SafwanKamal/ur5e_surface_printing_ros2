"""GUI needle/TCP editing: same geometry as set_needle_tcp, safe writes, GUI confirmation."""
import math
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing_gui'))
sys.path.insert(0, str(ROOT / 'src/ur5e_toolheads'))
from surface_printing_gui import tool_config as tc  # noqa: E402
from ur5e_toolheads.set_needle_tcp import calculate_tcp, needle_for_flange_distance  # noqa: E402


class ToolConfig(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.ws = Path(folder.name) / 'ws'
        target = self.ws / tc.TOOL_FILE
        target.parent.mkdir(parents=True)
        shutil.copy(ROOT / tc.TOOL_FILE, target)
        self.file = target
        for name, value in (('BACKUP_DIR', Path(folder.name) / 'backups'),
                            ('PRESET_FILE', Path(folder.name) / 'presets.yaml')):
            patcher = patch.object(tc, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_committed_tool_geometry(self):
        info = tc.describe(tc.load(self.ws))
        # Mount equals UR flange->tool0, so tool0 -> probe_tcp is tcp_xyz itself.
        self.assertAlmostEqual(info['flange_to_tip_mm'], 298.01536, places=4)
        self.assertAlmostEqual(info['needle_length_mm'], 200.0)

    def test_preview_matches_command_line_tool(self):
        config = tc.load(self.ws)
        result = tc.preview(config, flange_mm=108)
        length = needle_for_flange_distance(config, 108)
        xyz, _ = calculate_tcp(config, length)
        self.assertAlmostEqual(result['needle_length_mm'], length)
        self.assertTrue(all(abs(a - b) < 1e-12 for a, b in zip(result['tcp_xyz'], xyz)))
        self.assertAlmostEqual(result['flange_to_tip_mm'], 108.0, places=6)
        self.assertAlmostEqual(result['shift_mm'][2], 108.0 - 298.01536, places=4)
        self.assertAlmostEqual(tc.preview(config, length_mm=25)['needle_length_mm'], 25)
        for bad in (dict(length_mm=-1), dict(length_mm=201), dict(flange_mm=0), dict(flange_mm=400), {}):
            with self.assertRaises(ValueError):
                tc.preview(config, **bad)

    def test_apply_writes_uncalibrated_and_keeps_everything_else(self):
        before = tc.load(self.ws)
        result = tc.preview(before, flange_mm=108)
        backup = tc.apply(self.ws, result)
        after = tc.load(self.ws)
        self.assertFalse(after['calibrated'])
        self.assertAlmostEqual(after['needle_length_mm'], result['needle_length_mm'])
        for key in ('enabled', 'mount_xyz', 'mount_rpy', 'mesh_xyz', 'mesh_rpy', 'mesh_scale',
                    'syringe_outlet_cad_mm', 'coarse_collision'):
            self.assertEqual(after[key], before[key], key)
        self.assertEqual(yaml.safe_load(backup.read_text()), before)
        self.assertNotIn(backup.parent, self.file.parents)  # backups never land in the repo

    def test_confirm_requires_matching_live_tf(self):
        tc.apply(self.ws, tc.preview(tc.load(self.ws), flange_mm=108))
        expected = tc.tip_in_tool0(tc.load(self.ws))
        with self.assertRaises(ValueError):
            tc.confirm(self.ws, None)
        stale = [expected[0], expected[1], expected[2] + 0.19]  # stack still running the old needle
        with self.assertRaises(ValueError):
            tc.confirm(self.ws, stale)
        self.assertFalse(tc.load(self.ws)['calibrated'])
        tc.confirm(self.ws, [round(v, 6) for v in expected])
        self.assertTrue(tc.load(self.ws)['calibrated'])

    def test_confirming_does_not_require_a_restart(self):
        before = tc.geometry_print(self.ws)
        tc.apply(self.ws, tc.preview(tc.load(self.ws), flange_mm=108))
        changed = tc.geometry_print(self.ws)
        self.assertNotEqual(before, changed)
        tc.confirm(self.ws, tc.tip_in_tool0(tc.load(self.ws)))
        self.assertEqual(changed, tc.geometry_print(self.ws))

    def test_parse_tf2_echo_and_presets(self):
        lines = ['At time 0.0', '- Translation: [0.096750, 0.002000, 0.298015]',
                 '- Rotation: in Quaternion [0.000, 0.000, 0.000, 1.000]',
                 '- Translation: [0.096750, 0.002000, 0.108000]']
        self.assertEqual(tc.parse_tf_echo(lines), [0.09675, 0.002, 0.108])
        self.assertIsNone(tc.parse_tf_echo(['Waiting for transform tool0 -> probe_tcp']))
        self.assertIn(tc.PRIMARY_PRESET, tc.presets())
        tc.save_preset('My nozzle', {'length': 12.5})
        self.assertEqual(tc.presets()['My nozzle'], {'length': 12.5})
        with self.assertRaises(ValueError):
            tc.save_preset(tc.PRIMARY_PRESET, {'flange': 100})


if __name__ == '__main__':
    unittest.main()
