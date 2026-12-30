import csv
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
for package in ('surface_printing_gui', 'syringe_controller'):
    sys.path.insert(0, str(ROOT/'src'/package))

from surface_printing_gui.recorder import Recorder, decode
from surface_printing_gui.scope import draw
from syringe_controller.serial_backend import SerialBackend
from syringe_controller.cycles import V7
from test_serial_safety import Port


class V7Checks(unittest.TestCase):
    def test_sketch(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = str(Path(folder)/'check')
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Werror', '-Itests/firmware_stub',
                            'tests/test_v7.cpp', '-o', exe], cwd=ROOT, check=True)
            subprocess.run([exe], check=True)

    def test_csv_and_graph(self):
        rec = Recorder()
        self.assertEqual(decode('S 0 0 -1 0 1200 800 32 0')['force_N'], '')
        with tempfile.TemporaryDirectory() as folder:
            rec.begin(folder)
            t = rec.start_ns
            rec.inbox.put((t+1000, 'TX BOTTOM'))
            rec.inbox.put((t+2000, 'S 50 -12 12 14 1010 272 60 6'))
            rec.inbox.put((t+50002000, 'MARK BOTTOM -14 SPAN 14'))
            rec.inbox.put((t+50003000, 'S 100 -14 14 14 1020 544 62 0'))
            rec.drain()
            rec.event('GUI', 'Command, "quoted"')
            with rec.finish().open() as f:
                rows = list(csv.DictReader(f))
            samples = [r for r in rows if r['kind'] == 'sample']
            self.assertEqual(len(samples), 2)
            self.assertEqual(samples[0]['elapsed_s'], '0.000002')
            self.assertEqual(samples[1]['bottom'], '1')
            self.assertEqual(samples[1]['depth_steps'], '14')
            self.assertEqual(samples[1]['force_N'], '0.544')
            self.assertIn('bottom = 1', [r['event'] for r in rows])
            self.assertIn('Command, "quoted"', [r['event'] for r in rows])
            canvas = Mock()
            canvas.winfo_width.return_value = 930
            canvas.winfo_height.return_value = 400
            draw(canvas, rec.samples, rec.events, t/1e9+1, 30)
            lines = [c for c in canvas.create_line.call_args_list if c.kwargs.get('width') == 2]
            self.assertEqual(len(lines), 4)
            self.assertTrue(any('dash' in c.kwargs for c in canvas.create_line.call_args_list))

    def test_exclusive_seek_and_stop(self):
        port = Port()
        backend = SerialBackend(port, protocol=V7)
        self.addCleanup(backend.close)
        for stop in (False, True):
            result = []
            port.commands.clear()
            worker = threading.Thread(target=lambda: result.append(backend.instrument('TOP', .8)))
            worker.start()
            for _ in range(50):
                if 'TOP' in port.commands:
                    break
                time.sleep(.005)
            self.assertFalse(backend.reserve('action'))
            if stop:
                self.assertTrue(backend.stop())
            else:
                port.rx.put(b'MARK TOP 23 SPAN 0\nDONE 0\n')
            worker.join(1)
            self.assertEqual(result[0][0], not stop)
            self.assertIsNone(backend.owner)

    def test_rejection_is_recoverable(self):
        port = Port()
        backend = SerialBackend(port, protocol=V7)
        self.addCleanup(backend.close)
        port.reply = False
        threading.Timer(.03, lambda: port.rx.put(b'REJECT UNLOADED_ZERO_RANGE\n')).start()
        self.assertFalse(backend.instrument('TARE', 1)[0])
        self.assertFalse(backend.fault)
        port.reply = True
        self.assertTrue(backend.instrument('TARE', 1)[0])
