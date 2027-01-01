"""Exercise production geometry and monitor logic without a ROS installation.

AST loading removes ROS imports/constructors only; tested methods are unchanged.
This is not a ROS transport or hardware integration test.
"""
import ast
import math
import sys
import time
import unittest
import tempfile
import yaml
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'src/surface_printing/surface_printing'
sys.path.insert(0, str(SRC.parent))
from surface_printing.demo_geometry import demo_offsets, validate_budget, validate_pulse_budget
from surface_printing.convert_surface_csv import multiply


def extract(filename, names, namespace):
    tree = ast.parse((SRC / filename).read_text())
    tree.body = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in names]
    for n in tree.body:
        if isinstance(n, ast.ClassDef):
            n.bases = []
            n.body = [f for f in n.body if not isinstance(f, ast.FunctionDef) or f.name != '__init__']
    exec(compile(tree, str(SRC / filename), 'exec'), namespace)
    return namespace


common = extract('common.py', ['validate_trajectory','speed_scaling_fraction'], {'math': math})
validate = common['validate_trajectory']
speed_scaling_fraction = common['speed_scaling_fraction']
monitor = extract('execute_surface_print.py', ['PrintNode'],
                  {'math': math, 'time': time, 'Empty': lambda: None,
                   'speed_scaling_fraction': speed_scaling_fraction})['PrintNode']


class DemoSafety(unittest.TestCase):
    def node(self):
        n = monitor()
        now = time.monotonic()
        n.cleaning = False; n.error = ''; n.monitoring = True; n.extruding = False
        n.deadline = now + 30; n.joints_received = now; n.simulation = False
        n.scale_received = now; n.scale = n.baseline_scale = .5
        n.joint_names = ['a']; n.joints = NS(name=['a'], position=[0.01])
        n.motion_reference = [0.]; n.motion_seen = False; n.last_motion = now
        n.flow_started = now; n.last_health = now; n.health = 'MOVING'
        n.max_volume = 1.; n.effective_flow = 1.; n.last_ping = 0.
        n.frequency_mode = False; n.step_rate = 175.; n.max_pulses = 3000
        n.keepalive = Mock()
        return n

    def test_measured_motion(self):
        n = self.node(); n.tick(); self.assertTrue(n.motion_seen)

    def test_completion_during_cycle_start_triggers_cleanup(self):
        n = self.node()
        n.cycle_start_pending = True
        n.result_future = NS(done=lambda:True)
        with self.assertRaisesRegex(RuntimeError, 'waiting for cyclic extrusion ACK'):
            n.tick()

    def test_stale_joints(self):
        n = self.node(); n.joints_received -= 1
        with self.assertRaisesRegex(RuntimeError, 'joint feedback stale'): n.tick()

    def test_stale_scaling(self):
        n = self.node(); n.scale_received -= 1
        with self.assertRaisesRegex(RuntimeError, 'speed-scaling feedback stale'): n.tick()

    def test_paused_and_changed_scaling(self):
        for scale in [0, float('nan'), .25, 25., 101.]:
            n = self.node(); n.scale = scale
            if scale in (.25,25.):
                with self.assertRaisesRegex(RuntimeError,'changed'): n.tick()
            else:
                with self.assertRaises(RuntimeError): n.tick()

    def test_speed_scaling_driver_formats(self):
        self.assertEqual(speed_scaling_fraction(.12),.12)
        self.assertEqual(speed_scaling_fraction(12.),.12)

    def test_missing_and_invalid_joint(self):
        for names, positions in [([], []), (['a'], [float('nan')])]:
            n = self.node(); n.joints = NS(name=names, position=positions)
            with self.assertRaises(RuntimeError): n.tick()

    def test_stall(self):
        n = self.node(); n.motion_reference = [.01]; n.last_motion -= 2
        with self.assertRaisesRegex(RuntimeError, 'No measured'): n.tick()

    def test_time_limit(self):
        n = self.node(); n.deadline = 0
        with self.assertRaisesRegex(RuntimeError, 'Maximum execution'): n.tick()

    def test_volume_limit(self):
        n = self.node(); n.extruding = True; n.flow_started -= 10; n.max_volume = .01
        with self.assertRaisesRegex(RuntimeError, 'volume budget'): n.tick()

    def test_frequency_ignores_uncalibrated_volume(self):
        n=self.node(); n.extruding=True; n.frequency_mode=True
        n.max_volume=.000001; n.effective_flow=float('nan')
        n.tick()
        n.keepalive.publish.assert_called_once()

    def test_pulse_limit_stops(self):
        n=self.node(); n.extruding=True; n.frequency_mode=True
        n.flow_started-=1; n.max_pulses=100
        with self.assertRaisesRegex(RuntimeError,'pulse budget'): n.tick()

    def test_frequency_preserves_status_checks(self):
        n=self.node(); n.extruding=True; n.frequency_mode=True
        n.flow_started-=2; n.health='IDLE'
        with self.assertRaisesRegex(RuntimeError,'not moving'): n.tick()

    def test_pulse_budget_includes_scaling_and_stop_reserve(self):
        validate_pulse_budget(10+3,175,100,3000)
        with self.assertRaisesRegex(ValueError,'pulse budget'):
            validate_pulse_budget(10/.5+3,175,100,3000)

    def test_long_runs_use_configured_duration(self):
        validate_pulse_budget(650,200,900,0)
        validate_budget(650,.1,900,2)
        with self.assertRaisesRegex(ValueError,'time or pulse budget'):
            validate_pulse_budget(650,200,600,0)
        with self.assertRaisesRegex(ValueError,'time or volume budget'):
            validate_budget(650,.1,600,2)
        for limit in [0,-1,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):
                validate_pulse_budget(650,200,limit,0)
            with self.assertRaises(ValueError):
                validate_budget(650,.1,limit,2)

    def test_invalid_frequency_budgets(self):
        for rate in [-1,0,175.5,5001,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):validate_pulse_budget(1,rate,100,3000)
        for pulses in [-1,1.5,float('nan')]:
            with self.assertRaises(ValueError):validate_pulse_budget(1,175,100,pulses)

    def test_no_fixed_pulse_cap(self):
        validate_pulse_budget(50,200,100,0)
        validate_pulse_budget(50,200,100,10000)
        n=self.node(); n.extruding=True; n.frequency_mode=True
        n.max_pulses=0; n.flow_started-=20
        n.tick()

    def test_frequency_service_is_direct(self):
        request=extract('execute_surface_print.py',['extrusion_request'],
                        {'SetExtrusion':NS(Request=NS),'SetFlow':NS(Request=NS)})['extrusion_request']
        n=NS(frequency_mode=True,step_rate=175.,extrusion_direction=-1,frequency=object())
        client,req=request(n,None)
        self.assertIs(client,n.frequency)
        self.assertEqual(vars(req),dict(enabled=True,direction=-1,step_rate_hz=175.))
        n.frequency_mode=False;n.flow=object()
        client,req=request(n,1.)
        self.assertIs(client,n.flow)
        self.assertEqual(vars(req),dict(enabled=True,flow_ml_per_min=1.,retract=False))

    def test_executor_frequency_without_flow_calibration(self):
        # Exercise production run() through physical check and extrusion with
        # fake ROS services/actions. No hardware/ROS transport is tested here.
        namespace={'math':math,'time':time,'Path':Path,'yaml':yaml,
                   'RobotTrajectory':lambda:NS(joint_trajectory=NS(joint_names=['a'])),
                   'set_message_fields':lambda *a:None,
                   'validate_trajectory':lambda t:10.,'load_bounds':lambda **k:None,
                   'check_state':lambda *a:None,'check_trajectory':lambda *a:None,
                   'live_model':lambda n:('xml','hash'),'verify_tcp_speed':lambda *a:None,
                   'require_real_model':lambda x:None,'calibrated_tool':lambda x:None,
                   'require_controller_mode':lambda *a,**k:None,'check_scene':lambda *a:None,
                   'start_matches':lambda *a:None,'validate_budget':validate_budget,
                   'validate_pulse_budget':validate_pulse_budget,
                   'speed_scaling_fraction':speed_scaling_fraction,
                   'SetExtrusion':NS(Request=NS),'SetFlow':NS(Request=NS),
                   'Trigger':NS(Request=NS),'ExecuteTrajectory':NS(Goal=NS),
                   'GoalStatus':NS(STATUS_SUCCEEDED=4)}
        run=extract('execute_surface_print.py',['run','extrusion_request'],namespace)['run']
        with tempfile.TemporaryDirectory() as folder:
            plan=Path(folder)/'plan.yaml'
            plan.write_text(yaml.safe_dump(dict(schema='surface_print_plan_v2',
                created_unix_sec=time.time(),trajectory={},link_name='probe_tcp',
                model_sha256='hash',cartesian_speed_mm_s=10)))
            params=dict(trajectory_path=str(plan),extrude=True,
                        execute=True,hardware_confirmed=True,max_duration_sec=100.)
            def parameter(key,default):
                if key in ('flow_ml_per_min','max_volume_ml'):
                    self.fail('Frequency mode must not read flow/volume settings')
                return params.get(key,default)
            result=NS(status=4,result=NS(error_code=NS(val=1)))
            goal=NS(accepted=True,get_result_async=lambda:result,add_done_callback=lambda f:None)
            n=NS(record=Mock(),parameter=parameter,fresh_joints=lambda:None,scale=1.,
                 scale_received=time.monotonic(),motion_seen=True,late_goal=lambda f:None,
                 frequency=Mock(),flow=Mock(),stop=Mock(),robot=Mock(),tick=Mock(),
                 wait=lambda response,timeout:response,effective_flow=0.,get_logger=lambda:Mock())
            n.robot.send_goal_async.return_value=goal
            n.stop.call_async.return_value=NS(success=True)
            n.frequency.call_async.return_value=NS(success=True)
            run(n)
            self.assertEqual([v.args[0].split()[0] for v in n.record.call_args_list], ["TRAJECTORY_ACCEPTED", "EXTRUSION_STARTED", "COMPLETED"])
            req=n.frequency.call_async.call_args.args[0]
            self.assertEqual(vars(req),dict(enabled=True,direction=-1,step_rate_hz=200.))
            n.flow.call_async.assert_not_called()
            self.assertEqual(n.stop.call_async.call_count,2)
            self.assertFalse(n.extruding)
            # Cyclic print checks V5 before sending the trajectory, waits for
            # measured progress and stops even mid-cycle when MoveIt returns.
            events=[]
            params.update(cycle_push_steps=10, cycle_retract_steps=4, max_duration_sec=200.)
            result.done=lambda: False
            def progress(*args, **kwargs):
                events.append('motion')
                n.motion_seen=True
            namespace.update(StartCyclicExtrusion=NS(Request=lambda:NS(check_only=False)),
                             rclpy=NS(spin_once=progress), validate_trajectory=lambda t:150.)
            n.cyclic=Mock()
            n.cyclic.call_async.side_effect=lambda req: (
                events.append('probe' if req.check_only else 'cycle') or NS(success=True))
            n.stop.call_async.side_effect=lambda req: events.append('stop') or NS(success=True)
            n.robot.send_goal_async.side_effect=lambda req: events.append('goal') or goal
            n.motion_seen=False
            run(n)
            self.assertEqual(events,['stop','probe','goal','motion','cycle','stop'])
            req=n.cyclic.call_async.call_args.args[0]
            self.assertEqual((req.push_steps,req.retract_steps,req.step_rate_hz,req.timeout_ms),
                             (10,4,200,155000))
            events.clear()
            n.cyclic.call_async.side_effect=lambda req:NS(success=False,message='Requires V5')
            with self.assertRaisesRegex(RuntimeError,'Requires V5'):
                run(n)
            self.assertEqual(events,['stop'])
            n.stop.call_async.side_effect=None
            n.robot.send_goal_async.side_effect=None
            params.update(cycle_push_steps=0,cycle_retract_steps=0)
            namespace['validate_trajectory']=lambda t:10.
            # Completed motion remains successful even when measured speed
            # exceeds maximum or target coverage is low: telemetry is report-only.
            namespace.update(
                configured_limits=lambda *a: {'a':(.1,.1)},
                verify_constant=lambda *a: dict(coverage_fraction=.99,path_length_mm=100.),
                TCPModel=lambda *a:object(),
                SpeedTracker=lambda *a:NS(report=lambda:dict(
                    measured_average_mm_s=.8,measured_peak_mm_s=2.,
                    measured_coverage=.1,measurement_windows=20,
                    measured_max_exceeded=True)))
            saved=yaml.safe_load(plan.read_text())
            saved.update(average_cartesian_speed_mm_s=.6,max_cartesian_speed_mm_s=.7,
                         velocity_scale=.03,acceleration_scale=.03)
            plan.write_text(yaml.safe_dump(saved))
            logger=Mock();n.get_logger=lambda:logger
            params["start_tolerance_rad"] = .005
            namespace["start_matches"] = Mock()
            run(n)
            # The speed band must never relax either joint start check.
            self.assertEqual([c.args[2] for c in namespace["start_matches"].call_args_list], [.005, .005])
            self.assertGreaterEqual(logger.warning.call_count,2)
            self.assertFalse(n.extruding)
            # The opposite endpoint must not prevent departure. A destination
            # switch or shared blocker must still prevent dispatch.
            for direction, tag in [(-1, 'Retract: top D12'), (1, 'Plunge: bottom D11')]:
                params['extrusion_direction'] = direction
                n.stop.call_async.return_value = NS(success=True, message='STOP acknowledged; V7 unavailable: '+tag)
                n.robot.send_goal_async.reset_mock()
                run(n)
                n.robot.send_goal_async.assert_called_once()
                params['extrusion_direction'] = -direction
                n.robot.send_goal_async.reset_mock()
                with self.assertRaisesRegex(RuntimeError, tag):
                    run(n)
                n.robot.send_goal_async.assert_not_called()
            n.stop.call_async.return_value = NS(success=True,
                message='STOP acknowledged; V7 unavailable: Force zero missing | Retract: top D12')
            with self.assertRaisesRegex(RuntimeError, 'Force zero missing'):
                run(n)
            n.robot.send_goal_async.assert_not_called()
            n.stop.call_async.return_value=NS(success=True,
                message='STOP acknowledged; fault remains latched: Invalid firmware step count')
            with self.assertRaisesRegex(RuntimeError, 'faulted before robot motion'):
                run(n)
            n.robot.send_goal_async.assert_not_called()

    def test_dead_syringe(self):
        n = self.node(); n.extruding = True; n.flow_started -= 2; n.health = 'IDLE'
        with self.assertRaisesRegex(RuntimeError, 'not moving'): n.tick()

    def test_stale_syringe(self):
        n = self.node(); n.extruding = True; n.flow_started -= 2; n.last_health -= 2
        with self.assertRaisesRegex(RuntimeError, 'Syringe status stale'): n.tick()

    def test_fault_and_keepalive(self):
        n = self.node(); n.extruding = True; n.tick()
        n.keepalive.publish.assert_called_once()
        n.status(NS(data='FAULT WATCHDOG'))
        with self.assertRaisesRegex(RuntimeError, 'WATCHDOG'): n.tick()

    def test_late_acceptance_is_cancelled(self):
        n = self.node(); n.abort_pending_goal = True
        handle = Mock(accepted=True); future = Mock(); future.result.return_value = handle
        n.late_goal(future); handle.cancel_goal_async.assert_called_once()

    def test_shapes(self):
        for shape in ['line', 'circle', 'square']:
            p = demo_offsets(shape, 30)
            self.assertEqual(p[0], (0., 0.))
            self.assertLessEqual(max(math.dist(a,b) for a,b in zip(p,p[1:])), .00100001)
            if shape != 'line': self.assertLess(math.dist(p[0], p[-1]), 1e-10)

    def test_budget_rejects_invalid_and_excessive(self):
        validate_budget(20, 1, 60, 1)
        for args in [(20, float('nan'),60,1), (70,1,60,2), (60,5,60,1), (10,6,60,2)]:
            with self.assertRaises(ValueError): validate_budget(*args)

    def test_quaternion_composition(self):
        q = (0, 0, math.sin(math.pi/4), math.cos(math.pi/4))
        rotated = multiply(multiply(q, (1,0,0,0)), (0,0,-q[2],q[3]))
        self.assertAlmostEqual(rotated[0], 0); self.assertAlmostEqual(rotated[1], 1)

    def test_trajectory_rejections(self):
        def point(x, t):
            return NS(positions=[x], velocities=[], accelerations=[], effort=[],
                      time_from_start=NS(sec=t, nanosec=0))
        a, b = point(0,0), point(.1,1)
        trajectory = NS(joint_trajectory=NS(joint_names=['a'], points=[a,b]),
                        multi_dof_joint_trajectory=NS(points=[]))
        self.assertEqual(validate(trajectory), 1)
        for x,t in [(float('nan'),1),(.4,1),(.1,0)]:
            trajectory.joint_trajectory.points[1] = point(x,t)
            with self.assertRaises(ValueError): validate(trajectory)


if __name__ == '__main__': unittest.main()
