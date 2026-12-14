"""GUI reliability contracts: generators, budgets, plan expiry, failure reasons.

Pure-Python checks; no ROS installation or display server is required.
"""
from pathlib import Path
import queue
import signal
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing_gui'))
from surface_printing_gui.commands import (  # noqa: E402
    MAX_DURATION_SEC, PLAN_MAX_AGE_SEC, SHAPE_FIELDS, SHAPES, Session, PlanGate, bounded,
    budget_problems, capture, execution, failure_reason, read_plan_info)
from surface_printing_gui.mock_results import MockFeedback, rehearsal_blockers  # noqa: E402
from surface_printing_gui.processes import ProcessManager  # noqa: E402


def params(argv):
    return {a.split(':=', 1)[0]: a.split(':=', 1)[1] for a in argv if ':=' in a}


class Generators(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.mock = Session('mock', 78, str(self.root))
        self.csv = self.root / 'p.csv'

    def test_every_shape_builds_an_argv(self):
        for shape in SHAPES:
            argv = capture(self.mock, shape, 10, 'xy', -1, self.csv, 3, 0.5, 0.1)
            self.assertEqual(argv[:2], ['ros2', 'run'], shape)
            self.assertIn(f'output_path:={self.csv}', argv)
            self.assertTrue(SHAPE_FIELDS[shape])

    def test_planar_options_and_parameter_types(self):
        argv = capture(self.mock, 'line', 10, 'xy', 1, self.csv, 1, 0.5, 0.25,
                       passes='3', angle='45', spacing='0.25')
        p = params(argv)
        self.assertEqual(argv[3], 'make_demo_path')
        # ROS rejects int values for double parameters, so floats must look like floats.
        self.assertEqual((p['passes'], p['angle_deg'], p['spacing_mm'], p['direction']),
                         ('3', '45.0', '0.25', '1.0'))
        for bad in (dict(passes=0), dict(passes=1.5), dict(spacing=0.05), dict(angle='x')):
            with self.assertRaises(ValueError):
                capture(self.mock, 'circle', 10, 'xy', 1, self.csv, 1, 0.5, 0.25, **bad)

    def test_lead_generators_follow_documented_contract(self):
        p = params(capture(self.mock, 'lead_circle', 0, 'xy', -1, self.csv, 0, 0, 0,
                           lead_in=10, inner_diameter=2, bead_width=0.5, spacing=0.1, passes=2))
        self.assertEqual((p['lead_in_mm'], p['inner_diameter_mm'], p['bead_width_mm'], p['passes']),
                         ('10.0', '2.0', '0.5', '2'))
        argv = capture(self.mock, 'lead_helix', 0, 'xy', -1, self.csv, 10, 0.5, 0.1,
                       lead_in=10, inner_diameter=2, bead_width=0.5)
        self.assertEqual(argv[3], 'make_lead_helix_path')
        self.assertEqual(params(argv)['simulation'], 'true')
        argv = capture(self.mock, 'column_tube', 0, 'xy', -1, self.csv, 3, 0, 0.1,
                       lead_in=10, inner_diameter=10, bead_width=0.5, overlap=0.2, column_count=0)
        self.assertEqual(params(argv)['column_count'], '0')
        for bad in (dict(column_count=3), dict(column_count=5), dict(bead_width=0), dict(overlap=1)):
            options = dict(lead_in=10, inner_diameter=10, bead_width=0.5, overlap=0.2, column_count=0)
            options.update(bad)
            with self.assertRaises(ValueError):
                capture(self.mock, 'column_tube', 0, 'xy', -1, self.csv, 3, 0, 0.1, **options)
        with self.assertRaises(ValueError):
            capture(self.mock, 'lead_helix', 0, 'xy', -1, self.csv, 1, 2, 0.1)


class Budgets(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.plan = Path(folder.name) / 'plan.yaml'
        self.plan.write_text('fixture')
        self.mock = Session('mock', 78, folder.name)

    def test_executor_stop_reserve_is_mirrored(self):
        # The nominal 10 mm tube plans to ~63.7 s; the old default 60 s budget fails.
        problems, fix = budget_problems(63.66, 60, 200, 0, 1, 1)
        self.assertTrue(problems)
        self.assertEqual(fix, {'duration': '68'})
        self.assertEqual(budget_problems(63.66, 68, 200, 0, 1, 1), ([], {}))
        # A 65 s budget passes the check-only step but fails at execution (+3 s).
        self.assertTrue(budget_problems(63.66, 65, 200, 0, 1, 1)[0])

    def test_pulse_and_legacy_volume_budgets(self):
        problems, fix = budget_problems(10, 60, 200, 2000, 1, 1)
        self.assertTrue(problems)
        self.assertGreaterEqual(int(fix['max_pulses']), 2600)
        self.assertFalse(budget_problems(10, 60, 200, 0, 1, 1)[0])
        problems, fix = budget_problems(63.66, 100, 0, 0, 1, 1)
        self.assertTrue(problems)
        self.assertGreaterEqual(float(fix['volume']), 66.66 / 60)

    def test_duration_limit_and_start_tolerance(self):
        argv = execution(self.mock, self.plan, False, False, False, 1, MAX_DURATION_SEC, 1, 200, 0, 0.005)
        p = params(argv)
        self.assertEqual(p['max_duration_sec'], '3600.0')
        self.assertEqual(p['max_plan_age_sec'], '1200.0')
        self.assertEqual(p['start_tolerance_rad'], '0.005')
        self.assertNotIn('start_tolerance_rad', params(execution(self.mock, self.plan, False, False, False,
                                                                 1, 60, 1, 200, 0)))
        for bad in (0, 0.05, 'x'):
            with self.assertRaises(ValueError):
                execution(self.mock, self.plan, False, False, False, 1, 60, 1, 200, 0, bad)


class PlanInfoAndFailures(unittest.TestCase):
    def test_plan_info_age_and_tolerance_of_bad_files(self):
        with tempfile.TemporaryDirectory() as folder:
            plan = Path(folder) / 'plan.yaml'
            now = time.time()
            plan.write_text(f'duration_sec: 63.5\ncreated_unix_sec: {now - 100}\nline_id: 0\n'
                            'trajectory: {joint_trajectory: {points: [1, 2, 3]}}\n')
            info = read_plan_info(plan, now=now)
            self.assertAlmostEqual(info['duration'], 63.5)
            self.assertAlmostEqual(info['age'], 100, places=3)
            self.assertEqual(info['points'], 3)
            for text in ('fake plan', 'duration_sec: -1', 'duration_sec: nan', ':::'):
                plan.write_text(text)
                self.assertIsNone(read_plan_info(plan))
            self.assertIsNone(read_plan_info(Path(folder) / 'missing.yaml'))

    def test_failure_reason_from_real_output(self):
        executor = ['[INFO] [1.0] [execute_surface_print]: Planned target-speed coverage',
                    '[ERROR] [1.1] [execute_surface_print]: Demo aborted: Trajectory exceeds configured '
                    'time or pulse budget', '[ros2run]: Process exited with failure 1']
        self.assertEqual(failure_reason(executor), 'Trajectory exceeds configured time or pulse budget')
        planner = ['Traceback (most recent call last):', '  File "x.py", line 1',
                   'RuntimeError: First position is 3.20 mm / 0.00 deg from nozzle. Move first.']
        self.assertTrue(failure_reason(planner).startswith('First position is 3.20 mm'))
        launch = ['[move_group-3] [ERROR] [1.0] [move_group.x]: No 3D sensor plugin(s) defined',
                  'boom: something else']
        self.assertEqual(failure_reason(launch), 'boom: something else')
        self.assertEqual(failure_reason([]), '')

    def test_expired_plan_blocks_mock_rehearsal(self):
        gate = PlanGate()
        sig = ('job', 'hash')
        gate.plan_finished(sig, True)
        gate.check_finished(sig, True)
        feedback = MockFeedback()
        base = dict(same_session=True, busy=False, isolated=True, confirmed=True,
                    feedback=feedback, gate=gate, signature=sig)
        self.assertFalse(any('expired' in r for r in rehearsal_blockers(**base)))
        self.assertTrue(any('expired' in r for r in rehearsal_blockers(**base, expired=True)))
        self.assertEqual(PLAN_MAX_AGE_SEC, 1200)


class ProcessControl(unittest.TestCase):
    def test_bounded_diagnostic_cannot_hold_the_console(self):
        argv = bounded([sys.executable, '-c', 'import time; print("tick", flush=True); time.sleep(30)'], 1)
        self.assertEqual(argv[:4], ['timeout', '--signal=INT', '--kill-after=2s', '1s'])
        manager = ProcessManager()
        start = time.monotonic()
        job = manager.start('diag', argv, Session('mock', 78, str(ROOT)))
        code = self.wait_exit(manager)
        elapsed = time.monotonic() - start
        self.assertLess(elapsed, 6)
        self.assertGreaterEqual(elapsed, .9)
        # Some timeout implementations return 137 after the 2s kill grace.
        # Keep a forced kill visible as a failure in the GUI, even when bounded.
        self.assertTrue(job.argv_timeout(124))
        self.assertFalse(job.argv_timeout(137))
        if code == 137:
            self.assertGreaterEqual(elapsed, 2.9)
        else:
            self.assertTrue(job.argv_timeout(code), (code, manager.output("diag")))
        self.assertIn('tick', manager.output('diag'))

    def test_force_escalates_but_never_for_motion(self):
        manager = ProcessManager()
        stubborn = ('import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); '
                    'print("up", flush=True); time.sleep(60)')
        manager.start('stubborn', [sys.executable, '-c', stubborn], Session('mock', 78, str(ROOT)))
        self.assertEqual(manager.events.get(timeout=5)[2], 'up')
        manager.interrupt('stubborn')
        time.sleep(0.3)
        self.assertIsNone(manager.jobs['stubborn'].process.poll())
        self.assertEqual(manager.force('stubborn'), signal.SIGTERM)
        self.assertLess(self.wait_exit(manager), 0)
        manager.start('motion', [sys.executable, '-c', 'import time; time.sleep(30)'],
                      Session('mock', 78, str(ROOT)), kind='motion')
        try:
            with self.assertRaises(ValueError):
                manager.force('motion')
        finally:
            manager.interrupt('motion')
            self.wait_exit(manager)

    def wait_exit(self, manager):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            try:
                event, name, value = manager.events.get(timeout=0.2)
            except queue.Empty:
                continue
            if event == 'exit':
                manager.reap(name)
                return value
        self.fail('process did not exit')


if __name__ == '__main__':
    unittest.main()


class CliOutcomes(unittest.TestCase):
    """ros2 CLI exits 0 on rejected/aborted goals and refused STOPs (captured output)."""
    ABORTED = ['Waiting for an action server to become available...', 'Goal accepted with ID: 8fe5',
               'Result:', '    success: false', 'message: DONE count differs from command', '',
               'Goal finished with status: ABORTED']

    def test_pump_outcomes(self):
        from surface_printing_gui.commands import action_outcome
        self.assertIn('REJECTED', action_outcome('Pump dispense', ['Sending goal:', 'Goal was rejected.']))
        self.assertEqual(action_outcome('Pump dispense', self.ABORTED),
                         'pump goal ABORTED – DONE count differs from command')
        ok = self.ABORTED[:-1] + ['Goal finished with status: SUCCEEDED']
        self.assertEqual(action_outcome('Pump dispense', ok), '')
        self.assertIn('not available', action_outcome(
            'Pump dispense', ['Action server is not available after waiting 5 seconds.']))

    def test_refused_stop_is_flagged(self):
        from surface_printing_gui.commands import action_outcome
        refused = ['response:', "std_srvs.srv.Trigger_Response(success=False, message='STOP unconfirmed')"]
        self.assertTrue(action_outcome('STOP request 2', refused).startswith('STOP NOT CONFIRMED'))
        self.assertEqual(action_outcome('STOP request 2', [refused[0], refused[1].replace('False', 'True')]), '')

    def test_registered_csv_without_point_index_previews(self):
        from surface_printing_gui.mock_results import read_path
        with tempfile.TemporaryDirectory() as folder:
            csv = Path(folder) / 'world.csv'
            csv.write_text('line_id,x,y,z,qx,qy,qz,qw\n0,.5,0,.1,0,0,0,1\n0,.501,0,.1,0,0,0,1\n'
                           '1,.6,0,.1,0,0,0,1\n0,.502,0,.1,0,0,0,1\n')
            self.assertEqual([p[0] for p in read_path(csv, 0)], [.5, .501, .502])
