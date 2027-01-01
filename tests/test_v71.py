"""Offline timing, optional bag, robot dropout and actual firmware frame tests."""
import ast
import csv
import json
import queue
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
for package in ('surface_printing_gui', 'syringe_controller'):
    sys.path.insert(0, str(ROOT/'src'/package))
from syringe_controller.timing import MegaClock
from syringe_controller.readiness import blockers
from surface_printing_gui.recorder import Recorder, decode
from surface_printing_gui.tcp_stream import RobotFeed, TcpSamples, TCP_FIELDS
from surface_printing_gui.scope import draw
from surface_printing_gui.bag import Bag


def frame(tick, pulses):
    return f'U{tick%2**32:08X}{pulses%2**32:08X}FFFFFFFB0005006403E8000004E23C3{tick%2**32:08X}'


def fake_node():
    path = ROOT/'src/syringe_controller/syringe_controller/syringe_serial_node.py'
    cls = next(it for it in ast.parse(path.read_text()).body if isinstance(it, ast.ClassDef))
    cls.bases = []
    cls.body = [m for m in cls.body if m.name in ('_status', '_publish')]
    env = dict(queue=queue, json=json, String=NS, time=time, blockers=blockers)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), env)
    node = env[cls.name]()
    node.mega_clock = MegaClock()
    node.backend = NS(snapshot=lambda: {"fault": ""})
    node.lost_records = 0
    node.lines = queue.Queue()
    node.records = Mock()
    node.publisher = Mock()
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=time.time_ns()), ros_time_is_active=False)
    return node


class Upgrade(unittest.TestCase):
    def test_real_firmware_packet(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = str(Path(folder)/'test')
            subprocess.run(['g++', '-std=c++11', '-Itests/firmware_stub', 'tests/test_v7.cpp',
                            '-o', exe], check=True, cwd=ROOT)
            packet = subprocess.check_output([exe], text=True).splitlines()[0]
            line, meta = MegaClock().decode(packet, 10**12, 10**18)
            self.assertEqual(decode(line)['motor_steps'], -123)
            self.assertEqual(decode(line)['adc_counts'], 100.5)
            self.assertEqual(line.split()[6], '-1250')
            self.assertEqual(meta['pulse_count'], 2**32-16)

    def test_extended_travel_packet(self):
        packet = frame(10000, 7) + '0102'
        line, _ = MegaClock().decode(packet, 10**12, 10**18)
        self.assertEqual(decode(line)['depth_steps'], 65541)
        self.assertEqual(decode(line)['span_steps'], 131172)

    def test_fractional_window_rate(self):
        clock = MegaClock()
        clock.decode(frame(50000, 6), 10**12, 10**18)
        _, sample = clock.decode(frame(100000, 12)[:-8]+f'{98000:08X}', 10**12+50000000, 10**18)
        self.assertEqual(sample['pulse_hz'], 125)
        self.assertEqual(sample['pulse_window_hz'], 120)

    def test_rollover_delay_and_reset(self):
        clock = MegaClock()
        base = 2**32-20000
        _, first = clock.decode(frame(base, -4), 10**13, 10**18)
        _, second = clock.decode(frame(base+50000, 6), 10**13+60000000, 10**18+60000000)
        self.assertEqual(second['pulse_hz'], 200)
        self.assertEqual(second['mega_us'], base+50000)
        self.assertEqual(second['pulse_count'], 2**32+6)
        self.assertEqual(second['sample_ros_ns']-first['sample_ros_ns'], 50_000_000)
        self.assertAlmostEqual(second['estimated_delay_ms']-first['estimated_delay_ms'], 10)
        _, reset = clock.decode(frame(100, 0), 10**13+100000000, 0, False)
        self.assertEqual(reset['pulse_hz'], '')
        self.assertEqual(reset['sample_ros_ns'], '')
        with self.assertRaises(ValueError):
            clock.decode('Ubad', 1, 2)

    def test_syringe_only_csv(self):
        rec = Recorder()
        node = fake_node()
        with tempfile.TemporaryDirectory() as folder:
            rec.domain = 77
            with patch('surface_printing_gui.recorder.Bag', side_effect=FileNotFoundError('No rosbag2')):
                rec.begin(folder, bag=True)
            self.assertIn('unavailable', rec.bag_error)
            for line in ['TX CYCLE -5 5 3 200', frame(50_000, 0), frame(100_000, 10), 'DONE 30 POS -5']:
                node._status(line)
            node._publish()
            for call in node.records.publish.call_args_list:
                rec.inbox.put(json.loads(call.args[0].data))
            rec.event('GUI', 'Start test')
            with rec.finish().open() as f:
                rows = list(csv.DictReader(f))
            self.assertTrue(all(r['ros_time_ns'] and r['monotonic_ns'] for r in rows))
            samples = [r for r in rows if r['kind'] == 'sample']
            self.assertEqual(len(samples), 2)
            self.assertEqual(float(samples[-1]['pulse_hz']), 200)
            self.assertEqual(samples[0]['motor_steps'], samples[1]['motor_steps'])
            self.assertTrue(all(not r[k] for r in samples for k in TCP_FIELDS))
            self.assertIn('Start test', [r['event'] for r in rows])
            self.assertIn('TX CYCLE -5 5 3 200', [r['event'] for r in rows])

    def test_tcp_and_disconnect(self):
        tcp = TcpSamples()
        rows = []
        for i in range(6):
            stamp = 10**9 + i*50_000_000
            sample = tcp.update(stamp, stamp, (100+i*.15, 50+i*.2, -30))
            rows.append((stamp/1e9, dict(sample, top=0, bottom=0, pulse_hz=80, force_N=2, depth_steps=i)))
        self.assertAlmostEqual(sample['tcp_speed_mm_s'], 5)
        self.assertAlmostEqual(sample['tcp_vx_mm_s'], 3)
        self.assertAlmostEqual(sample['tcp_vy_mm_s'], 4)
        self.assertEqual(tcp.update(stamp+300000000, stamp, (0, 0, 0)), {})
        self.assertNotIn('tcp_speed_mm_s', tcp.update(stamp+400000000, stamp+400000000, (0, 0, 0)))
        canvas = Mock()
        canvas.winfo_width.return_value, canvas.winfo_height.return_value = 1050, 550
        draw(canvas, rows, [], 1.3, 12)
        lines = [c for c in canvas.create_line.call_args_list if c.kwargs.get('width') == 2]
        self.assertEqual(len(lines), 9)
        robot = RobotFeed.__new__(RobotFeed)
        robot.buffer = Mock()
        robot.buffer.lookup_transform.side_effect = LookupError
        robot.samples = tcp
        robot.unavailable = LookupError
        robot.Time = NS
        self.assertEqual(robot.sample(stamp), {})

    def test_optional_bag(self):
        with tempfile.TemporaryDirectory() as folder, patch('subprocess.Popen') as launch:
            bag = Bag(Path(folder)/'run.csv', 77)
            argv = launch.call_args.args[0]
            self.assertIn('/syringe/record', argv)
            self.assertIn('/tf', argv)
            self.assertEqual(launch.call_args.kwargs['env']['ROS_DOMAIN_ID'], '77')
            bag.proc.poll.return_value = 1
            self.assertIn('exited', bag.poll())
