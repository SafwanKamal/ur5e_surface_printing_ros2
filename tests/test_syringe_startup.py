import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/syringe_controller'))
from syringe_controller.serial_backend import await_ready, V7

READY = f'READY {V7}_1\r\n'.encode()
IDLE = b'U0004B3F00000000000000000FFFF000003E30000698020000000000\r\n'


class Startup(unittest.TestCase):
    def test_normal_open(self):
        port = Mock()
        port.read.side_effect = [READY[:11], READY[11:]]
        self.assertEqual(await_ready(port, 10, Mock()), V7)
        port.reset_input_buffer.assert_not_called()

    @patch('syringe_controller.serial_backend.time.sleep')
    @patch('syringe_controller.serial_backend.time.monotonic', side_effect=range(20))
    def test_stream_without_banner(self, now, sleep):
        port = Mock()
        port.read.side_effect = [IDLE * 3, READY]
        port.reset_input_buffer.side_effect = lambda: self.assertFalse(port.dtr)
        self.assertEqual(await_ready(port, 10, Mock()), V7)
        sleep.assert_called_once_with(.5)
        port.reset_input_buffer.assert_called_once()
        self.assertTrue(port.dtr)

    def test_no_reset_on_motion_or_unknown_and_no_bypass(self):
        for data, resets in [(IDLE[:47]+b'3'+IDLE[48:], 0), (b'other\n', 0), (IDLE, 1)]:
            port = Mock()
            port.read.return_value = data*3
            with patch('syringe_controller.serial_backend.time.monotonic', side_effect=range(30)), \
                 patch('syringe_controller.serial_backend.time.sleep'):
                with self.assertRaisesRegex(RuntimeError, 'READY'):
                    await_ready(port, 10, Mock())
            self.assertEqual(port.reset_input_buffer.call_count, resets)
