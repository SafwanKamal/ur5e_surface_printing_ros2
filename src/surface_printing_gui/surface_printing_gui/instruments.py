"""Physical pump controls and CSV toolbar for PrintingApp."""
import json
import time
import tkinter as tk
from tkinter import ttk, messagebox

from .recorder import Recorder, rename_csv
from .scope import Scope


class Instruments:
    def instrument_bar(self):
        self.rec = Recorder()
        self.scope = None
        self.bag_enabled = tk.BooleanVar(value=False)
        self.pump_readiness = tk.StringVar()
        self.sensor_text = tk.StringVar(value='Select physical mode to connect to V7.')
        self.logger_text = tk.StringVar()
        bar = ttk.Frame(self.root, padding=(14, 2, 14, 4))
        bar.pack(fill='x')
        self.record_button = ttk.Button(bar, text='Start CSV log', style='Primary.TButton',
                                        command=lambda: self.guard(self.toggle_record))
        self.record_button.pack(side='left')
        ttk.Button(bar, text='Live graph', command=self.show_scope).pack(side='left', padx=8)
        self.bag_check = ttk.Checkbutton(bar, text='ROS bag', variable=self.bag_enabled)
        self.bag_check.pack(side='left', padx=(0, 10))
        ttk.Label(bar, textvariable=self.logger_text).pack(side='left')

    def show_scope(self):
        if self.scope is None:
            self.scope = Scope(self)
        self.scope.win.deiconify()
        self.scope.win.lift()

    def toggle_record(self):
        if self.rec.file:
            dest = self.rec.finish()
            if self.rec.error:
                raise OSError(self.rec.error)
            self.log('Logger', f'Saved {self.rec.count} samples and events to {dest}')
            self.save_recording(dest, self.rec.count)
        else:
            self.poll_instruments()
            self.rec.begin(bag=self.bag_enabled.get())
            self.log('Logger', f'Writing {self.rec.path}')
        self.poll_instruments()

    def save_recording(self, path, count):
        # The CSV is already closed. Do not grab the console or block Pump STOP.
        win = tk.Toplevel(self.root)
        win.title('Save CSV')
        win.transient(self.root)
        panel = ttk.Frame(win, padding=18)
        panel.pack(fill='both', expand=True)
        ttk.Label(panel, text=f'{count:,} samples plus events saved in {path.parent}').pack(anchor='w')
        ttk.Label(panel, text='File name • recording start in UTC').pack(anchor='w', pady=(12, 4))
        entry = ttk.Entry(panel, width=54)
        entry.pack(fill='x')
        entry.insert(0, path.name)
        entry.selection_range(0, len(path.stem))
        entry.focus_set()
        status = tk.StringVar(value='Closing this window keeps the UTC name.')
        ttk.Label(panel, textvariable=status, wraplength=440).pack(anchor='w', pady=8)

        def save(event=None):
            try:
                dest = rename_csv(path, entry.get())
            except FileExistsError:
                status.set('That name is already in use. Choose another name.')
                return
            except (ValueError, OSError) as exc:
                status.set(str(exc))
                return
            if self.rec.path == path:
                self.rec.path = dest
            self.log('Logger', f'CSV saved to {dest}')
            win.destroy()

        ttk.Button(panel, text='Save', style='Primary.TButton', command=save).pack(side='right')
        ttk.Button(panel, text='Keep UTC name', command=win.destroy).pack(side='right', padx=8)
        win.bind('<Return>', save)
        win.bind('<Escape>', lambda event: win.destroy())

    def poll_instruments(self):
        rec = self.rec
        try:
            s = self.session()
            domain = None if s.simulation else s.domain
        except ValueError:
            domain = None
        if domain != rec.domain and rec.file:
            self.log('Logger', f'Domain changed. Closing {rec.path}', tag='warn')
        rec.connect(domain)
        rec.drain()
        if domain is None:
            readiness = ''
        elif not rec.last:
            readiness = 'Waiting for syringe data. Check the controller and ROS domain.'
        elif time.monotonic() - rec.last > .5:
            readiness = f'Syringe data stale ({time.monotonic()-rec.last:.1f} s). Check USB and controller.'
        elif rec.plunge_issues is None:
            readiness = 'Live readiness unavailable. Update and restart the syringe controller.'
        elif rec.plunge_issues:
            readiness = 'Extrusion blocked\n' + '\n'.join('• ' + issue for issue in rec.plunge_issues)
        elif rec.latest.get('mode') != 'idle':
            readiness = 'Pump active • ' + rec.latest['mode']
        else:
            readiness = 'Syringe ready to plunge'
        if self.pump_readiness.get() != readiness:
            self.pump_readiness.set(readiness)
        active = rec.file is not None
        self.record_button.configure(text='Stop & save CSV' if active else 'Start CSV log')
        self.bag_check.configure(state='disabled' if active else 'normal')
        d = rec.latest
        if time.monotonic()-rec.last > 1:
            summary = 'No live V7 data' if domain is not None else 'Mock mode • events only'
            self.sensor_text.set(summary)
        else:
            force = f"{d['force_N']:.3f} N" if d['force_N'] != '' else 'Tare required' if d['sensor_ok'] else 'Sensor fault'
            depth = d['depth_steps'] if d['depth_steps'] != '' else '—'
            span = d['span_steps'] or '—'
            marks = 'Calibrated' if d['top_marked'] and d['bottom_marked'] else (
                'Saved span • referenced' if d['span_steps'] and depth != '—' else 'Reference travel')
            summary = f"{force}    •    {depth} / {span} steps    •    {d['mode']}"
            self.sensor_text.set(f"{summary}    •    {marks}    •    Motor {d['motor_steps']:+d}\n"
                                 f"Top D12   {'ON' if d['top'] else 'off'}   {'✓ 0' if d['top_marked'] else 'unmarked'}"
                                 f"       Bottom D11   {'ON' if d['bottom'] else 'off'}   "
                                 f"{span if d['bottom_marked'] else 'unmarked'}      ADC {d['adc_counts']:.1f}")
        prefix = f'● Recording {rec.count:,}   |   ' if active else ''
        if 'pulse_hz' in d and d['pulse_hz'] != '' and time.monotonic()-rec.last < 1:
            summary += f"    •    {d['pulse_hz']:.1f} Hz"
            summary += '    •    TCP live' if 'tcp_ros_ns' in d else '    •    Syringe only'
        if rec.bag or rec.bag_error:
            prefix += (rec.bag.poll() if rec.bag else rec.bag_error)+'   |   '
        self.logger_text.set('CSV error: '+rec.error if rec.error else prefix+summary)

    def instrument_card(self, parent):
        card = self.card(parent, 'V7  /  Travel and force',
                         'Unload the plunger before zeroing. Check both switches by hand. Seek only with the syringe uncoupled.')
        ttk.Label(card, textvariable=self.sensor_text).grid(row=1, column=0, columnspan=3, sticky='w')
        ttk.Label(card, textvariable=self.pump_readiness, wraplength=820, justify='left').grid(
            row=2, column=0, columnspan=3, sticky='w', pady=4)
        self.field(card, 'seek_top_hz', 'Top seek frequency (Hz)', '100', numeric=(15, 5000, True))
        self.field(card, 'seek_bottom_hz', 'Bottom seek frequency (Hz)', '100', numeric=(15, 5000, True))
        self.buttons(card, [('Zero force', lambda: self.instrument('tare')),
                            ('Go to top & mark', lambda: self.instrument('seek_top')),
                            ('Go to bottom & mark', lambda: self.instrument('seek_bottom')),
                            ('Clear span', lambda: self.instrument('clear_travel')),
                            ('Pump STOP', lambda: self.request_stop(pump_only=True))])

    def force_card(self, parent):
        card = self.card(parent, 'V7  /  Force calibration and bounded PI control',
                         'Use a known load for calibration. PI changes pump speed to track the force target. Verify the fixture and gains first.')
        self.field(card, 'force_n', 'Known load or target (N)', '')
        self.field(card, 'force_rate', 'PI maximum (Hz)', '100')
        self.field(card, 'force_ms', 'PI duration (ms)', '1000')
        self.buttons(card, [('Calibrate known load', lambda: self.instrument('cal')),
                            ('Run force control', lambda: self.instrument('press')),
                            ('Pump STOP', lambda: self.request_stop(pump_only=True))])

    def instrument(self, key):
        s = self.session()
        if s.simulation or self.rec.domain != s.domain or time.monotonic()-self.rec.last > 1:
            raise ValueError('Connect to live V7 in physical mode first.')
        moving = key in ('seek_top', 'seek_bottom', 'press')
        if self.rec.latest['mode'] != 'idle':
            raise ValueError('Stop the pump before calibration.')
        if key in ('seek_bottom', 'press', 'cal') and not self.rec.latest['tared']:
            raise ValueError('Zero force without load first.')
        service, typ, args = key, 'std_srvs/srv/Trigger', '{}'
        if key in ('seek_top', 'seek_bottom'):
            from .commands import integer
            hz = integer(self.get(key + '_hz'), 'Seek frequency (Hz)', 15, 5000)
            service, typ = 'seek_limit', 'syringe_interfaces/srv/SeekLimit'
            args = json.dumps(dict(toward_top=key == 'seek_top', step_rate_hz=hz))
        if key in ('cal', 'press'):
            from .commands import number
            mn = round(number(self.get('force_n'), 'Force', 0, 40)*1000)
            hz = int(self.get('force_rate')) if moving else 0
            ms = int(self.get('force_ms')) if moving else 0
            if not 0 < mn < 40000 or (moving and not (1 <= hz <= 5000 and 1 <= ms <= 1000000)):
                raise ValueError('Check force (0–40 N exclusive), Hz (1–5000) and duration (1–1000000 ms).')
            service, typ = 'force', 'syringe_interfaces/srv/ForceControl'
            args = json.dumps(dict(calibrate=not moving, millinewtons=mn, max_hz=hz, duration_ms=ms))
        prompts = {'clear_travel': 'Erase both stored travel limits? The next seek will run to its physical switch.',
                   'seek_top': 'Retract (+) toward D12 and mark the top?',
                   'seek_bottom': 'Push (−) toward D11 and mark the bottom?',
                   'tare': 'Confirm the plunger is unloaded and zero the force reading.',
                   'press': 'Run closed-loop force control? '+args,
                   'cal': 'Confirm the specified known load is applied. '+args}
        if service == 'seek_limit':
            prompts[key] += f'\nTarget frequency: {hz} Hz. This seek ignores saved step limits.'
        note = ('\nConfirm free stroke, direction, working switches and independent power stop.' if moving else '')
        if not messagebox.askyesno('V7 syringe', prompts[key]+note, default='no'):
            return
        if self.session() != s or time.monotonic()-self.rec.last > 1:
            raise ValueError('Session or telemetry changed. Check the pump.')
        self.run('Pump '+key, ['ros2', 'service', 'call', '/syringe/'+service, typ, args],
                 session=s, kind='motion' if moving else 'command')
