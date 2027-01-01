import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
for package in ('syringe_controller', 'surface_printing_gui'):
    sys.path.insert(0, str(ROOT/'src'/package))
from syringe_controller.readiness import blockers
from surface_printing_gui.app import PrintingApp
from test_v71 import fake_node
import json
import time


class Readiness(TestCase):
    def test_all_blockers(self):
        reasons = ' '.join(blockers((0, 3, -1, 0, 70000), 1000))
        for text in ['A0', 'Zero force', 'both endpoints', 'Both D12 and D11']:
            self.assertIn(text, reasons)
        self.assertNotIn('70.000', reasons)
        self.assertIn('bottom D11', blockers((0,52,0,0,0), 0)[0])
        self.assertIn('top D12', blockers((0,56,-1,0,0), 0)[0])
        self.assertIn('either switch', blockers((0,48,-1,100,0), 0)[0])
        self.assertIn('40.001 N', blockers((0,60,50,100,40001), 0)[0])
        self.assertIn('0.65 s', blockers((0,60,50,100,1), 650000000)[0])
        self.assertIn('No V7 sample', blockers(None, 0)[0])

    def test_saved_span_and_direction(self):
        for flags in (52, 56, 60):
            self.assertFalse(blockers((0,flags,10,100,0),0))
            for switch, depth, prefix in [(1,0,'Retract:'), (2,100,'Plunge:')]:
                reasons = blockers((0,flags+switch,depth,100,0),0)
                self.assertTrue(reasons and all(r.startswith(prefix) for r in reasons))
        self.assertIn('outside', blockers((0,60,101,100,0),0)[0])

    def test_live_node_to_display(self):
        node = fake_node()
        node._status('S 20 0 0 100 1000 0 61 0')
        node._status('S 30 0 100 100 1000 0 62 0')
        node._publish()
        first, second = [json.loads(c.args[0].data)[2]['plunge_issues']
                         for c in node.records.publish.call_args_list]
        self.assertEqual(first, [])
        self.assertIn('D11', ' '.join(second))
        self.assertIn('100/100', ' '.join(second))

    def test_visible_failure_preserves_plan(self):
        app = Mock()
        app.plan_expired.return_value = False
        app.session.return_value = NS(simulation=False, domain=77)
        app.rec = NS(domain=77, drain=Mock(), last=time.monotonic(),
                     plunge_issues=['Force zero missing', 'No travel span'])
        with self.assertRaisesRegex(ValueError, 'Force zero missing\\nNo travel span'):
            PrintingApp.execute_plan(app)
        app.run.assert_not_called()
        app.gate.invalidate.assert_not_called()
