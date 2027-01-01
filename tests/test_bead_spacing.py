"""Path GUI to generator integration without a display or robot."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/surface_printing_gui'), str(ROOT / 'src/surface_printing')]
from surface_printing import path_builder as pb
from surface_printing_gui.designer import BEAD_DEFAULTS, MODES, PathDesigner, apply_overlap


class BeadSpacing(unittest.TestCase):
    def test_manual_roundtrip_and_measured(self):
        for shape in ('tube', 'lead_helix', 'spiral', 'zigzag'):
            original = pb.defaults(shape)
            key = 'row_spacing' if shape == 'zigzag' else 'pitch'
            manual = original.copy()
            result = apply_overlap(original, dict(BEAD_DEFAULTS, mode=MODES[1]))
            self.assertEqual(result[key], .4)
            self.assertEqual(result['spacing'], original['spacing'])
            self.assertEqual(pb.build(result), pb.build(dict(original, **{key: .4})))
            self.assertEqual(apply_overlap(original, BEAD_DEFAULTS), manual)

    def test_columns_auto_even_and_rounded(self):
        spec = dict(pb.defaults('column_tube'), column_count=8, overlap=.7)
        result = apply_overlap(spec, dict(BEAD_DEFAULTS, mode=MODES[1], diameter_mm='.6'))
        info = pb.build(result)[2]
        self.assertEqual(result['bead_width'], .6)
        self.assertEqual(result['overlap'], .2)
        self.assertEqual(info['column_count'] % 2, 0)
        self.assertLessEqual(info['center_spacing_mm'], .48)
        self.assertEqual(spec['column_count'], 8)

    def test_capture_records_spherical_model(self):
        gui = PathDesigner.__new__(PathDesigner)
        gui.pb = pb
        gui.app = Mock()
        values = dict(BEAD_DEFAULTS, mode=MODES[2], flow_mm3_s=math.pi/6, duration_s=.125)
        gui.bead_inputs = {'lead_helix': {k: Mock() for k in values}}
        for key, var in gui.bead_inputs['lead_helix'].items():
            var.get.return_value = values[key]
        with tempfile.TemporaryDirectory() as tmp:
            fields = {'pd_'+k: v for k, v in pb.defaults('lead_helix').items()}
            fields.update(shape='lead_helix', world_csv=tmp+'/test.csv')
            gui.app.get.side_effect = lambda k: fields.get(k, '')
            preview = gui.spec()
            gui.generate()
            saved = json.loads(Path(tmp, 'test.request.json').read_text())
            self.assertEqual(preview, saved)
            self.assertAlmostEqual(saved['bead_width'], .5)
            self.assertAlmostEqual(saved['pitch'], .4)
            self.assertEqual(saved['bead_model']['duration_s'], .125)

    def test_invalid(self):
        for changes in (dict(alpha=1), dict(alpha=-.1), dict(diameter_mm='nan'),
                        dict(diameter_mm=0), dict(mode=MODES[2], flow_mm3_s=1, duration_s=-1)):
            inputs = dict(BEAD_DEFAULTS, mode=MODES[1])
            inputs.update(changes)
            with self.assertRaises(ValueError):
                apply_overlap(pb.defaults('tube'), inputs)
