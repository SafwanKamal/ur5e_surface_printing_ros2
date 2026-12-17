"""Fault injection tests; run with python -m unittest discover -s tests."""
import queue
import sys
import threading
import time
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/syringe_controller'))
from syringe_controller.serial_backend import SerialBackend
from syringe_controller.calibration import Calibration


class Port:
    def __init__(self):
        self.rx=queue.Queue(); self.commands=[]; self.reply=True; self.drop_start=False
    def write(self,data):
        cmd=data.decode().strip(); self.commands.append(cmd)
        if self.reply:
            if cmd=='PING': self.rx.put(b'PONG\n')
            elif not(self.drop_start and cmd.startswith('START')):
                self.rx.put(('ACK '+cmd.split()[0]+'\n').encode())
        return len(data)
    def read(self,n):
        try: return self.rx.get(timeout=.01)
        except queue.Empty: return b''
    def close(self): pass


class SerialSafety(unittest.TestCase):
    def setUp(self):
        self.port=Port(); self.backend=SerialBackend(self.port,ack_timeout=.08,heartbeat_period=.02)
    def tearDown(self): self.backend.close()
    def test_exclusive_reservation(self):
        self.assertTrue(self.backend.reserve('first'))
        self.assertFalse(self.backend.reserve('second'))
        self.assertFalse(self.backend.start('START -1 9','second'))
    def test_stop_prevents_delayed_start(self):
        self.assertTrue(self.backend.reserve('action'))
        self.assertTrue(self.backend.stop())
        self.assertFalse(self.backend.start('MOVE -10 9','action'))
    def test_lost_start_ack_stops_and_latches(self):
        self.port.drop_start=True; self.backend.reserve('action')
        self.assertFalse(self.backend.start('START -1 9','action'))
        self.assertIn('STOP',self.port.commands)
        self.assertTrue(self.backend.snapshot()['fault'])
    def test_expired_flow_lease_stops(self):
        owner=('flow',object()); self.backend.reserve(owner,lease_sec=.04)
        self.assertTrue(self.backend.start('START -1 9',owner))
        time.sleep(.12)
        self.assertFalse(self.backend.snapshot()['moving'])
        self.assertIn('STOP',self.port.commands)
    def test_leased_flow_can_run_beyond_110_seconds(self):
        owner=('flow',object())
        self.assertTrue(self.backend.reserve(owner,lease_sec=2.0))
        self.assertTrue(self.backend.start('START -1 275',owner))
        with self.backend.cv:
            self.backend.motion_started=time.monotonic()-315
        time.sleep(.08)
        self.assertTrue(self.backend.snapshot()['moving'])
        self.assertFalse(self.backend.snapshot()['fault'])
        self.assertIn('PING',self.port.commands)
        # A long run still stops promptly when its renewable lease expires.
        with self.backend.cv:
            self.backend.lease_deadline=time.monotonic()-1
        time.sleep(.08)
        self.assertFalse(self.backend.snapshot()['moving'])
        self.assertIn('STOP',self.port.commands)

    def test_stepper_manual_timeout(self):
        backend = SerialBackend(Port(), ack_timeout=.08, heartbeat_period=.02,
                                protocol='SYRINGE_STEPPER_RAMP_ENABLE_V5')
        self.addCleanup(backend.close)
        self.assertTrue(backend.reserve('action'))
        self.assertTrue(backend.start('MOVE -1000 1','action'))
        backend.motion_started=time.monotonic()-999
        time.sleep(.08)
        self.assertTrue(backend.snapshot()['moving'])
        backend.motion_started=time.monotonic()-1011
        time.sleep(.08)
        self.assertIn('Host maximum run time exceeded',backend.snapshot()['fault'])

    def test_unleased_motion_retains_host_timeout(self):
        self.assertTrue(self.backend.reserve('action'))
        self.assertTrue(self.backend.start('MOVE -2000 275','action'))
        with self.backend.cv:
            self.backend.motion_started=time.monotonic()-111
        time.sleep(.08)
        self.assertIn('Host maximum run time exceeded',self.backend.snapshot()['fault'])
        self.assertFalse(self.backend.snapshot()['moving'])
        self.assertIn('STOP',self.port.commands)

    def test_firmware_reset_latches(self):
        self.backend._line('READY SYRINGE_DEMO_V1')
        self.assertFalse(self.backend.reserve('action'))
    def test_malformed_count_preserves_evidence_and_latches(self):
        self.backend._line('PROGRESS invalid')
        self.assertIn('PROGRESS invalid', self.backend.snapshot()['fault'])
        self.assertTrue(self.backend.stop())
        self.assertFalse(self.backend.reserve('action'))
    def test_valid_count_feedback(self):
        self.backend._line('PROGRESS 200')
        self.assertEqual(self.backend.snapshot()['progress'], 200)
        self.backend._line('DONE 300')
        self.assertTrue(self.backend.snapshot()['done'])
        self.assertFalse(self.backend.snapshot()['fault'])
    def test_v3_protocol_commands_and_feedback(self):
        self.backend.close()
        self.port=Port()
        self.backend=SerialBackend(self.port,ack_timeout=.08,heartbeat_period=.02,
                                  protocol='SYRINGE_STEPPER_RAMP_ENABLE_V3')
        self.assertTrue(self.backend.restore_watchdog())
        self.assertEqual(self.port.commands, [])
        self.assertTrue(self.backend.stop())
        self.assertEqual(self.port.commands, ['ESTOP'])
        self.assertTrue(self.backend.reserve('action'))
        self.assertTrue(self.backend.start('MOVE -2000 200', 'action'))
        self.backend._line('PROGRESS -200 OF -2000')
        self.assertEqual(self.backend.snapshot()['progress'], 200)
        self.backend._line('DONE -2000 POS -4000')
        self.assertEqual(self.backend.snapshot()['completed'], 2000)
        self.assertTrue(self.backend.snapshot()['done'])
        self.assertFalse(self.backend.snapshot()['fault'])

    def test_v3_heartbeat_and_watchdog_grace(self):
        self.backend.close()
        self.port=Port()
        self.backend=SerialBackend(self.port,ack_timeout=.08,heartbeat_period=.02,
                                  protocol='SYRINGE_STEPPER_RAMP_ENABLE_V3')
        self.assertTrue(self.backend.reserve('action'))
        self.assertTrue(self.backend.start('MOVE -2000 200', 'action'))
        self.backend.last_rx=time.monotonic()-2
        time.sleep(.06)
        self.assertIn('PING', self.port.commands)
        self.assertFalse(self.backend.snapshot()['fault'])
    def test_feedback_loss_stops(self):
        self.backend.reserve('action'); self.backend.start('START -1 9','action')
        self.port.reply=False; self.backend.last_rx=time.monotonic()-2
        time.sleep(.14)
        self.assertIn('STOP',self.port.commands)
        self.assertTrue(self.backend.snapshot()['fault'])
    def test_restore_watchdog_before_motion(self):
        self.assertTrue(self.backend.restore_watchdog())
        self.assertEqual(self.port.commands[-2:],
                         ['WATCHDOG TIMEOUT 1500', 'WATCHDOG ON'])
        self.backend.reserve('action')
        self.assertFalse(self.backend.restore_watchdog())

    def test_restore_watchdog_failure_latches_and_stops(self):
        self.port.reply = False
        self.assertFalse(self.backend.restore_watchdog())
        self.assertIn('STOP', self.port.commands)
        self.assertTrue(self.backend.snapshot()['fault'])

    def test_calibration_rounding_and_direction(self):
        cal=Calibration()
        self.assertEqual(cal.volume(2),-1111)
        self.assertEqual(cal.flow(1)[0],9)
        for bad in (0,-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError): cal.flow(bad)
