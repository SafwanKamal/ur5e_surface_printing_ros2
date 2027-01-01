"""V7.1 acquisition. Serial receipt and GUI events share the host UTC clock."""
import csv
import json
import os
import queue
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

from .tcp_stream import RobotFeed, TCP_FIELDS
from .bag import Bag

BASE = ('utc', 'unix_ns', 'elapsed_s', 'kind', 'source', 'event', 'mega_ms',
          'motor_steps', 'depth_steps', 'span_steps', 'adc_counts', 'force_N',
          'top', 'bottom', 'top_marked', 'bottom_marked', 'tared', 'sensor_ok', 'mode')
FIELDS = BASE + ('ros_time_ns', 'monotonic_ns', 'mega_raw_us', 'mega_us', 'mega_offset_ns',
                 'sample_monotonic_ns', 'sample_ros_ns', 'estimated_delay_ms',
                 'pulse_count', 'pulse_hz', 'pulse_window_hz', 'last_rise_us') + TCP_FIELDS
MODES = ('idle', 'continuous', 'finite', 'cycle', 'stopping', 'seek top', 'seek bottom', 'force')


def rename_csv(original, name):
    """Rename within the log folder without clobbering an existing experiment."""
    name = name.strip()
    if not name or name in ('.', '..') or name.lower() == '.csv' or Path(name).name != name:
        raise ValueError('Enter a file name without a folder.')
    if not name.lower().endswith('.csv'):
        name += '.csv'
    dest = original.with_name(name)
    if dest != original:
        os.link(original, dest)
        original.unlink()
    return dest


def decode(line):
    _, tick, raw, depth, span, adc, mn, flags, mode = line.split()
    bits = [(int(flags) >> i) & 1 for i in range(6)]
    return dict(zip(BASE[6:], [int(tick), int(raw),
                int(depth) if bits[2] or (bits[3] and int(span)) else '',
                int(span) or '', int(adc)/10, int(mn)/1000 if all(bits[4:]) else '',
                *bits, MODES[int(mode)]], strict=True))


def subscribe(domain, inbox, stop, clocks):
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

        clocks.append(node.get_clock())
        try:
            robot = RobotFeed(node)
        except Exception as exc:
            robot = None
            inbox.put((time.time_ns(), f'TCP unavailable: {exc}'))

        def receive(msg):
            nonlocal robot
            try:
                stamp, line, *extra = json.loads(msg.data)
                stamp = int(stamp)
                if not isinstance(line, str) or (extra and not isinstance(extra[0], dict)):
                    raise ValueError
                timing = extra[0] if extra else {}
                meta = {k: timing[k] for k in FIELDS[len(BASE):] if k in timing}
                if 'plunge_issues' in timing:
                    meta['plunge_issues'] = timing['plunge_issues']
                if line.startswith('S ') and robot is not None:
                    try:
                        meta.update(robot.sample(meta.get('sample_ros_ns') or meta.get('ros_time_ns', stamp)))
                    except Exception as exc:
                        inbox.put((time.time_ns(), f'TCP disabled: {exc}'))
                        robot = None
                inbox.put((stamp, line, meta))
            except (ValueError, TypeError):
                inbox.put((time.time_ns(), 'Invalid record message'))

        node.create_subscription(String, '/syringe/record', receive, 500)
        try:
            while not stop.is_set():
                executor.spin_once(timeout_sec=.1)
        finally:
            clocks.clear()
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
    except Exception as exc:
        inbox.put((time.time_ns(), f'Monitor offline: {exc}'))


class Recorder:
    def __init__(self):
        self.file = None
        self.clocks = []
        self.bag = None
        self.bag_error = ''
        self.epoch = time.time_ns() - time.monotonic_ns()
        self.path = None
        self.error = ''
        self.samples = deque(maxlen=6500)
        self.events = deque(maxlen=500)
        self.latest = {}
        self.plunge_issues = None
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
        self.plunge_issues = None
        self.last = 0
        self.samples.clear()
        self.events.clear()
        self.clocks = []
        self.domain = domain
        self.inbox = queue.Queue()
        self.stop = threading.Event()
        if domain is not None:
            threading.Thread(target=subscribe, args=(domain, self.inbox, self.stop, self.clocks), daemon=True).start()

    def plot_time(self):
        return (time.monotonic_ns()+self.epoch)/1e9

    def begin(self, directory=None, bag=False):
        directory = Path(directory or Path.home()/'syringe_logs')
        directory.mkdir(parents=True, exist_ok=True)
        self.start_ns = time.time_ns()
        self.start_mono = time.monotonic_ns()
        seconds, fraction = divmod(self.start_ns, 10**9)
        start = datetime.fromtimestamp(seconds, timezone.utc).replace(microsecond=fraction//1000)
        name = start.strftime('syringe_%Y%m%dT%H%M%S_%fZ.csv')
        self.path = directory/name
        self.file = self.path.open('x', encoding='utf-8', newline='')
        self.writer = csv.DictWriter(self.file, FIELDS)
        self.error = ''
        self.count = 0
        try:
            self.writer.writeheader()
            self.event('Logger', f'Start recording on domain {self.domain}')
            if self.latest and time.monotonic()-self.last < 1:
                self.write(self.start_ns, 'snapshot', 'Mega', 'Initial state',
                           {k: self.latest[k] for k in BASE[6:]}, self.start_mono)
            self.bag = None
            self.bag_error = ''
            if bag and self.file:
                try:
                    if self.domain is None:
                        raise OSError('Select a physical domain for bags')
                    self.bag = Bag(self.path, self.domain)
                    self.event('Logger', f'Bag requested {self.bag.path}')
                except OSError as exc:
                    self.bag_error = 'Bag unavailable: '+str(exc)
                    self.event('Logger', self.bag_error)
        except OSError:
            self.close()
            raise

    def close(self):
        if self.bag:
            self.bag.finish()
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

    def write(self, stamp, kind, source, event, data=None, mono=None):
        if not self.file:
            return
        data = dict(data or {})
        mono = data.setdefault('monotonic_ns', mono if mono is not None else time.monotonic_ns())
        if mono < self.start_mono:
            return
        if 'ros_time_ns' not in data:
            clock = next(iter(self.clocks), None)
            data['ros_time_ns'] = clock.now().nanoseconds if clock is not None else stamp
        utc = datetime.fromtimestamp(stamp/1e9, timezone.utc).isoformat(timespec='microseconds')
        try:
            self.writer.writerow(dict(utc=utc, unix_ns=stamp, elapsed_s=f'{(mono-self.start_mono)/1e9:.6f}',
                                       kind=kind, source=source, event=event, **(data or {})))
            if kind == 'sample':
                self.count += 1
            if kind != 'sample' or self.count % 10 == 0:
                self.file.flush()
        except OSError as exc:
            self.error = str(exc)
            self.close()

    def event(self, source, message, stamp=None, mark=True, meta=None):
        stamp = stamp or time.time_ns()
        meta = meta or {}
        meta.setdefault('monotonic_ns', time.monotonic_ns())
        if mark:
            self.events.append(((meta['monotonic_ns']+self.epoch)/1e9, source, message))
        self.write(stamp, 'event', source, message, meta)

    def drain(self):
        for _ in range(2000):
            try:
                stamp, line, *extra = self.inbox.get_nowait()
            except queue.Empty:
                break
            meta = extra[0] if extra else {}
            if 'monotonic_ns' not in meta:
                # Legacy V7 envelope carries only system time.
                meta['monotonic_ns'] = stamp-self.start_ns+self.start_mono if self.file else stamp-self.epoch
                meta['ros_time_ns'] = stamp
            clock = {k: meta[k] for k in ('monotonic_ns', 'ros_time_ns') if k in meta}
            if not line.startswith('S '):
                self.event('Controller', line, stamp, not line.startswith('PROGRESS '), clock)
                continue
            try:
                data = decode(line)
                self.plunge_issues = meta.pop('plunge_issues', None)
                data.update(meta)
            except (ValueError, IndexError):
                self.event('Controller', 'Malformed telemetry ' + line, stamp, meta=clock)
                continue
            if self.last and clock['monotonic_ns']/1e9 - self.last > .5:
                self.event('Logger', 'Telemetry gap', stamp, meta=clock)
            for key in ('top', 'bottom', 'mode', 'sensor_ok', 'tared'):
                if self.latest and data[key] != self.latest[key]:
                    self.event('Mega', f'{key} = {data[key]}', stamp, meta=clock)
            self.last = clock['monotonic_ns']/1e9
            self.latest = data
            plot_ns = meta.get('sample_monotonic_ns', clock['monotonic_ns'])
            self.samples.append(((plot_ns+self.epoch)/1e9, data))
            self.write(stamp, 'sample', 'Mega', '', data)
