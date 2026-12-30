"""V7 acquisition. Serial receipt and GUI events share the host UTC clock."""
import csv
import json
import queue
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

FIELDS = ('utc', 'unix_ns', 'elapsed_s', 'kind', 'source', 'event', 'mega_ms',
          'motor_steps', 'depth_steps', 'span_steps', 'adc_counts', 'force_N',
          'top', 'bottom', 'top_marked', 'bottom_marked', 'tared', 'sensor_ok', 'mode')
MODES = ('idle', 'continuous', 'finite', 'cycle', 'stopping', 'seek top', 'seek bottom', 'force')


def decode(line):
    _, tick, raw, depth, span, adc, mn, flags, mode = line.split()
    bits = [(int(flags) >> i) & 1 for i in range(6)]
    return dict(zip(FIELDS[6:], [int(tick), int(raw),
                int(depth) if bits[2] or (bits[3] and int(span)) else '',
                int(span) or '', int(adc)/10, int(mn)/1000 if all(bits[4:]) else '',
                *bits, MODES[int(mode)]], strict=True))


def subscribe(domain, inbox, stop):
    """One read-only DDS subscriber. No Tk access or second serial connection."""
    try:
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String
        context = Context()
        context.init(args=[], domain_id=domain)
        node = Node('syringe_record_monitor', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        def receive(msg):
            try:
                stamp, line = json.loads(msg.data)
                inbox.put((int(stamp), str(line)))
            except (ValueError, TypeError):
                inbox.put((time.time_ns(), 'Invalid record message'))

        node.create_subscription(String, '/syringe/record', receive, 500)
        try:
            while not stop.is_set():
                executor.spin_once(timeout_sec=.1)
        finally:
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
    except Exception as exc:
        inbox.put((time.time_ns(), f'Monitor offline: {exc}'))


class Recorder:
    def __init__(self):
        self.file = None
        self.path = None
        self.error = ''
        self.samples = deque(maxlen=6500)
        self.events = deque(maxlen=500)
        self.latest = {}
        self.last = 0
        self.count = 0
        self.domain = None
        self.inbox = queue.Queue()
        self.stop = threading.Event()

    def connect(self, domain):
        if self.domain == domain:
            return
        self.stop.set()
        self.drain()
        if self.file:
            self.finish('Domain changed')
        self.latest = {}
        self.last = 0
        self.samples.clear()
        self.events.clear()
        self.domain = domain
        self.inbox = queue.Queue()
        self.stop = threading.Event()
        if domain is not None:
            threading.Thread(target=subscribe, args=(domain, self.inbox, self.stop), daemon=True).start()

    def begin(self, directory=None):
        directory = Path(directory or Path.home()/'syringe_logs')
        directory.mkdir(parents=True, exist_ok=True)
        self.start_ns = time.time_ns()
        name = datetime.now(timezone.utc).strftime('syringe_%Y%m%dT%H%M%S_%fZ.csv')
        self.path = directory/name
        self.file = self.path.open('x', encoding='utf-8', newline='')
        self.writer = csv.DictWriter(self.file, FIELDS)
        self.error = ''
        self.count = 0
        try:
            self.writer.writeheader()
            self.event('Logger', f'Start recording on domain {self.domain}')
            if self.latest:
                self.write(self.start_ns, 'snapshot', 'Mega', 'Initial state', self.latest)
        except OSError:
            self.close()
            raise

    def close(self):
        f, self.file = self.file, None
        if f:
            try:
                f.close()
            except OSError as exc:
                self.error = str(exc)

    def finish(self, why='Stop recording'):
        self.drain()
        self.event('Logger', why)
        self.close()
        return self.path

    def write(self, stamp, kind, source, event, data=None):
        if not self.file or stamp < self.start_ns:
            return
        utc = datetime.fromtimestamp(stamp/1e9, timezone.utc).isoformat(timespec='microseconds')
        try:
            self.writer.writerow(dict(utc=utc, unix_ns=stamp, elapsed_s=f'{(stamp-self.start_ns)/1e9:.6f}',
                                       kind=kind, source=source, event=event, **(data or {})))
            if kind == 'sample':
                self.count += 1
            if kind != 'sample' or self.count % 10 == 0:
                self.file.flush()
        except OSError as exc:
            self.error = str(exc)
            self.close()

    def event(self, source, message, stamp=None, mark=True):
        stamp = stamp or time.time_ns()
        if mark:
            self.events.append((stamp/1e9, source, message))
        self.write(stamp, 'event', source, message)

    def drain(self):
        for _ in range(2000):
            try:
                stamp, line = self.inbox.get_nowait()
            except queue.Empty:
                break
            if not line.startswith('S '):
                self.event('Controller', line, stamp, not line.startswith('PROGRESS '))
                continue
            try:
                data = decode(line)
            except (ValueError, IndexError):
                self.event('Controller', 'Malformed telemetry ' + line, stamp)
                continue
            if self.last and stamp/1e9 - self.last > .5:
                self.event('Logger', 'Telemetry gap', stamp)
            for key in ('top', 'bottom', 'mode', 'sensor_ok', 'tared'):
                if self.latest and data[key] != self.latest[key]:
                    self.event('Mega', f'{key} = {data[key]}', stamp)
            self.last = stamp/1e9
            self.latest = data
            self.samples.append((self.last, data))
            self.write(stamp, 'sample', 'Mega', '', data)
