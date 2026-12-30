import ast
import json
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/surface_printing_gui'))
from surface_printing_gui.instruments import Instruments


class SeekRates(unittest.TestCase):
    def test_independent_gui_settings(self):
        session = NS(simulation=False, domain=77)
        app = NS(session=lambda: session, run=Mock(),
                 get={'seek_top_hz': '275', 'seek_bottom_hz': '40'}.__getitem__,
                 rec=NS(domain=77, last=time.monotonic(), latest=dict(mode='idle', tared=True)))
        with patch('surface_printing_gui.instruments.messagebox.askyesno', return_value=True) as confirm:
            for end, rate in [('top', 275), ('bottom', 40)]:
                Instruments.instrument(app, 'seek_'+end)
                argv = app.run.call_args.args[1]
                self.assertEqual(argv[3], '/syringe/seek_limit')
                self.assertEqual(json.loads(argv[-1]), dict(toward_top=end=='top', step_rate_hz=rate))
                self.assertIn(str(rate)+' Hz', confirm.call_args.args[1])
            for bad in ('0', '14', '5001', '12.5', 'nan'):
                app.get = lambda k: bad
                with self.assertRaises(ValueError):
                    Instruments.instrument(app, 'seek_top')
            self.assertEqual(app.run.call_count, 2)

    def test_service_bounds_and_timeout(self):
        path = ROOT/'src/syringe_controller/syringe_controller/syringe_serial_node.py'
        cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef))
        cls.bases = []
        cls.body = [m for m in cls.body if m.name in ('_seek_limit', '_instrument')]
        env = dict(MANUAL_LIMIT_S=1000, SeekLimit=NS(Request=NS))
        exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), env)
        node = env[cls.name]()
        node.cal = NS(maximum_step_rate_hz=300)
        node.backend = NS(instrument=Mock(return_value=(True, 'ok')))
        node._status = Mock()
        for rate in (0, 14, 301, 5001):
            self.assertFalse(node._seek_limit(NS(step_rate_hz=rate, toward_top=True), NS()).success)
        node.backend.instrument.assert_not_called()
        node._seek_limit(NS(step_rate_hz=30, toward_top=False), NS())
        node.backend.instrument.assert_called_with('BOTTOM 30', 1005)
        node._seek_limit(NS(step_rate_hz=275, toward_top=True), NS())
        node.backend.instrument.assert_called_with('TOP 275', 1005)
        node._instrument('BOTTOM')(NS(), NS())
        node.backend.instrument.assert_called_with('BOTTOM', 1005)

    def test_seek_fault_display(self):
        from surface_printing_gui.commands import action_outcome
        reason = 'FAULT BOTH_LIMITS BOTTOM STEPS 12830 D12 1 D11 1'
        text = f"SeekLimit_Response(success=False, message='Firmware fault/reset: {reason}')"
        self.assertIn(reason, action_outcome('Pump seek_bottom', [text]))
        self.assertEqual(action_outcome('Pump seek_bottom', ['success=True']), '')
