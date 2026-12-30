"""Exercise GUI, production action callbacks and threaded serial I/O without ROS."""
import ast
import shutil
import subprocess
import tempfile
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
for package in ('syringe_controller', 'surface_printing_gui'):
    sys.path.insert(0, str(ROOT / 'src' / package))

from test_serial_safety import Port
from syringe_controller.calibration import Calibration
from syringe_controller.cycles import V4, V5, V6, V7, MANUAL_LIMIT_S, cycle_command, cycle_profile
from syringe_controller.serial_backend import SerialBackend
from syringe_controller.motion_profile import move_duration
from surface_printing_gui.commands import Session, cycle_pump, cycle_settings, action_outcome


class CyclePort(Port):
    done = 45

    def write(self, data):
        result = super().write(data)
        if data.startswith(b'CYCLE '):
            self.rx.put(b'PROGRESS 15 OF 45\n')
            self.rx.put(f'DONE {self.done} POS -15\n'.encode())
        return result


class PumpCycles(unittest.TestCase):
    def test_limits_and_preview(self):
        self.assertEqual(cycle_profile(1, 1, 50, 1), (100, 100.0))
        for args in [(0, 1, 1, 1), (1, -1, 1, 1), (1, 1, 0, 1),
                     (1, 1, 1, 5001), (1, 1, 501, 1), (1.1, 1, 1, 1),
                     (1, 1, 2499500, 4999)]:
            with self.assertRaises(ValueError):
                cycle_profile(*args)
        for a, b, bounds in [(10, 5, '+0 to +20'), (1, 2, '-3 to +1'), (7, 7, '+0 to +7')]:
            self.assertIn(bounds, cycle_settings(a, b, 3, 100)[1])

    def test_gui_gates(self):
        for mode, confirmed in [('mock', True), ('physical', False)]:
            with self.assertRaises(ValueError):
                cycle_pump(Session(mode, 77, str(ROOT)), 10, 5, 3, 100, confirmed)
        self.assertIn('REJECTED', action_outcome('Pump cycles', ['Goal was rejected']))

    def setUp(self):
        source = ROOT / 'src/syringe_controller/syringe_controller/syringe_serial_node.py'
        cls = next(c for c in ast.parse(source.read_text()).body if isinstance(c, ast.ClassDef))
        cls.bases = []
        cls.body = [m for m in cls.body if m.name in ('_convert', '_goal', '_execute', '_cyclic', '_leased_start')]
        self.kind = NS(Result=NS, Feedback=NS)
        self.volume = NS(Result=NS, Feedback=NS)
        env = dict(V5=V5, V6=V6, V7=V7, MANUAL_LIMIT_S=MANUAL_LIMIT_S, rclpy=NS(ok=lambda: True), GoalResponse=NS(ACCEPT=True, REJECT=False),
                   CyclePlunger=self.kind, DispenseVolume=self.volume, time=time,
                   cycle_command=cycle_command, move_duration=move_duration)
        exec(compile(ast.Module(body=[cls], type_ignores=[]), str(source), 'exec'), env)
        self.node = env[cls.name]()
        self.port = CyclePort()
        self.node.backend = SerialBackend(self.port, protocol=V4, ack_timeout=.25)
        self.addCleanup(self.node.backend.close)
        self.node.get_logger = Mock()
        self.node.margin = .5
        self.node.cal = Calibration()
        self.goal = NS(push_steps=10, retract_steps=5, cycles=3, step_rate_hz=100)

    def test_long_manual_moves(self):
        for protocol in (V5, V6, V7):
            self.node.backend.protocol = protocol
            self.node._convert(NS(steps=-1000, step_rate_hz=1), object())
            with self.assertRaises(ValueError):
                self.node._convert(NS(steps=-1001, step_rate_hz=1), object())
        goal = NS(push_steps=1, retract_steps=1, cycles=500, step_rate_hz=1)
        self.assertEqual(cycle_command(goal, self.node.cal, V6)[2], 1000)
        with self.assertRaisesRegex(ValueError, 'V6'):
            cycle_command(goal, self.node.cal, V5)

    def test_compatibility_and_direction(self):
        for old in ['SYRINGE_DEMO_V1', 'SYRINGE_STEPPER_RAMP_ENABLE_V3']:
            self.node.backend.protocol = old
            self.assertFalse(self.node._goal(self.goal, self.kind))
            self.assertEqual(self.port.commands, [])
            self.assertTrue(self.node._convert(NS(volume_ml=.1, flow_ml_per_min=1),
                                               self.volume)[0].startswith('MOVE -'))
        self.node.backend.protocol = V4
        self.node.cal = Calibration(extrusion_direction=1)
        self.assertEqual(self.node._convert(self.goal, self.kind)[0], 'CYCLE 10 5 3 100')
        self.node.cal = Calibration(maximum_step_rate_hz=50)
        self.assertFalse(self.node._goal(self.goal, self.kind))

    def execute(self, cancel=False):
        self.assertTrue(self.node.backend.restore_watchdog())
        self.assertTrue(self.node._goal(self.goal, self.kind))
        self.assertFalse(self.node._goal(self.goal, self.kind))
        handle = Mock(request=self.goal, is_cancel_requested=cancel)
        result = self.node._execute(handle, self.kind)
        self.assertIsNone(self.node.backend.owner)
        return result

    def test_print_preflight_lease_and_stop(self):
        req = NS(push_steps=10, retract_steps=4, step_rate_hz=200,
                 timeout_ms=185000, check_only=True)
        self.assertFalse(self.node._cyclic(req, NS()).success)  # V4
        self.node.backend.protocol = V5
        self.assertTrue(self.node._cyclic(req, NS()).success)
        self.assertEqual(self.port.commands, [])
        req.check_only = False
        self.assertTrue(self.node._cyclic(req, NS()).success)
        self.assertEqual(self.port.commands[0], 'CYCLE_RUN -10 4 185000 200')
        self.assertEqual(self.node.backend.lease_sec, 2.0)
        self.assertFalse(self.node._cyclic(req, NS()).success)
        self.assertTrue(self.node.backend.stop())
        self.assertIn('ESTOP', self.port.commands)
        self.assertIsNone(self.node.backend.owner)

    def test_correct_total(self):
        result = self.execute()
        self.assertTrue(result.success)
        self.assertEqual(result.steps_completed, 45)
        self.assertEqual(self.port.commands[0], 'CYCLE -10 5 3 100')

    def test_wrong_count_stops(self):
        self.port.done = 15
        self.assertFalse(self.execute().success)
        self.assertIn('ESTOP', self.port.commands)
        self.assertTrue(self.node.backend.fault)

    def test_cancel_before_start(self):
        self.assertFalse(self.execute(cancel=True).success)
        self.assertEqual(self.port.commands, ['ESTOP'])


@unittest.skipUnless(shutil.which("g++"), "Firmware simulation requires g++")
class FirmwareCycles(unittest.TestCase):
    def test_stepper_sketch(self):
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / 'stepper'
            subprocess.run(['g++', '-std=c++17', '-I', 'tests/firmware_stub',
                            'tests/test_firmware_v3.cpp', '-o', binary],
                           cwd=ROOT, check=True, timeout=60)
            subprocess.run([binary], check=True, timeout=15)
