import csv
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/surface_printing_gui'))
from surface_printing_gui.recorder import Recorder, rename_csv
from surface_printing_gui.tcp_stream import orientation, RobotFeed, TcpSamples, ORIENTATION
from surface_printing_gui.scope import draw


class OrientationCSV(unittest.TestCase):
    def test_angles(self):
        down = orientation(NS(x=2, y=0, z=0, w=0))
        self.assertEqual(down['needle_tilt_deg'], 0)
        self.assertEqual(down['tcp_qx'], 1)
        pitch = orientation(NS(x=0, y=1, z=0, w=1))
        self.assertAlmostEqual(pitch['tcp_pitch_deg'], 90)
        self.assertAlmostEqual(pitch['needle_tilt_deg'], 90)
        yaw = orientation(NS(x=0, y=0, z=1, w=1))
        self.assertAlmostEqual(yaw['tcp_yaw_deg'], 90)
        self.assertAlmostEqual(yaw['needle_tilt_deg'], 180)
        self.assertEqual(orientation(NS(x=0, y=0, z=0, w=0)), {})
        self.assertEqual(orientation(None), {})

    def test_world_pose_csv_and_graph(self):
        robot = RobotFeed.__new__(RobotFeed)
        robot.buffer = Mock()
        robot.Time = NS
        robot.samples = TcpSamples()
        robot.unavailable = LookupError
        robot.buffer.lookup_transform.return_value = NS(
            header=NS(stamp=NS(sec=1, nanosec=0)),
            transform=NS(translation=NS(x=.1, y=0, z=0), rotation=NS(x=1,y=0,z=0,w=1)))
        data = robot.sample(10**9)
        self.assertAlmostEqual(data['tcp_roll_deg'], 90)
        self.assertEqual(robot.sample(2*10**9), {})
        with tempfile.TemporaryDirectory() as temp:
            rec = Recorder()
            rec.begin(temp)
            for i in range(3):
                rec.inbox.put((rec.start_ns+i*50000000, 'S 50 -12 12 14 1010 272 60 6',
                               data.copy() if i < 2 else {}))
            with rec.finish().open() as f:
                rows = [row for row in csv.DictReader(f) if row['kind']=='sample']
            self.assertTrue(all(rows[0][key] for key in ORIENTATION))
            self.assertTrue(all(not rows[2][key] for key in ORIENTATION))
            canvas = Mock()
            canvas.winfo_width.return_value, canvas.winfo_height.return_value = 990, 440
            draw(canvas, rec.samples, [], rec.plot_time()+1, 30, 'Orientation')
            self.assertEqual(sum(c.kwargs.get('width') == 2 for c in canvas.create_line.call_args_list), 6)

    def test_default_and_rename(self):
        with tempfile.TemporaryDirectory() as temp:
            rec = Recorder()
            with patch('time.time_ns', return_value=1767225600123456789):
                rec.begin(temp)
                path = rec.finish()
            self.assertEqual(path.name, 'syringe_20260101T000000_123456Z.csv')
            before = path.read_bytes()
            self.assertEqual(rename_csv(path, path.name), path)
            other = path.with_name('taken.csv')
            other.write_text('other')
            with self.assertRaises(FileExistsError):
                rename_csv(path, 'taken')
            with self.assertRaises(ValueError):
                rename_csv(path, '../outside.csv')
            self.assertEqual(other.read_text(), 'other')
            new = rename_csv(path, 'PDMS 45 degrees')
            self.assertEqual(new.name, 'PDMS 45 degrees.csv')
            self.assertFalse(path.exists())
            self.assertEqual(new.read_bytes(), before)
