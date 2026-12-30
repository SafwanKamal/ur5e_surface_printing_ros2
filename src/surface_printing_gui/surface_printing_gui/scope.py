"""Live, aligned strip charts. Freezing the display never stops recording."""
import time
import tkinter as tk
from tkinter import ttk
from datetime import datetime

LANES = [('force_N', 'Force · N', '#007b73'), ('depth_steps', 'Depth · steps', '#3656bc'),
         ('top', 'Top · D12', '#ac551b'), ('bottom', 'Bottom · D11', '#863e91')]


ANGLES = [('needle_tilt_deg', 'Tilt · °', '#b34133'),
          ('tcp_roll_deg', 'Roll · °', '#0067ab'), ('tcp_pitch_deg', 'Pitch · °', '#008563'),
          ('tcp_yaw_deg', 'Yaw · °', '#984687')]
PULSE = ('pulse_hz', 'STEP · Hz', '#824599')
TCP = [('tcp_speed_mm_s', 'TCP · mm/s', '#b34133'),
       ('tcp_x_mm', 'X · mm', '#0067ab'), ('tcp_y_mm', 'Y · mm', '#008563'),
       ('tcp_z_mm', 'Z · mm', '#984687')]


def draw(canvas, points, events, end, seconds, view='Auto'):
    canvas.delete('all')
    w, h = canvas.winfo_width(), canvas.winfo_height()
    if w < 250 or h < 150:
        return
    left, right, base = 132, w-22, h-32
    start = end-seconds

    def x(t):
        return left + (right-left)*(t-start)/seconds

    for i in range(7):
        t = start + seconds*i/6
        canvas.create_line(x(t), 8, x(t), base, fill='#dfe6ec')
        canvas.create_text(x(t), base+15, text=f'{t-end:.0f} s', fill='#506277')
    for t, _, _ in events:
        if start <= t <= end:
            canvas.create_line(x(t), 6, x(t), base, fill='#d9a23d', dash=(3, 5))
    rows = [(t, d) for t, d in points if start <= t <= end]
    lanes = LANES.copy()
    if any('pulse_hz' in d for _, d in rows):
        lanes.insert(2, PULSE)
    if view == 'Orientation':
        lanes = [LANES[0], LANES[1]] + ANGLES
    elif view == 'TCP' or (view == 'Auto' and any('tcp_ros_ns' in d for _, d in rows)):
        lanes = lanes[:3] + TCP if view == 'TCP' else lanes + TCP
    for i, (key, label, color) in enumerate(lanes):
        binary = key in ('top', 'bottom')
        hi_y = base*i/len(lanes)+8
        lo_y = base*(i+1)/len(lanes)-8
        values = [d[key] for _, d in rows if d.get(key, '') != '']
        low, high = (0, 1) if binary or not values else (min(values), max(values))
        if high == low:
            high += 1
            low -= 1
        canvas.create_text(9, hi_y+4, text=label, anchor='w', fill=color)
        value = values[-1] if rows and rows[-1][1].get(key, '') != '' else '—'
        canvas.create_text(9, lo_y-4, text=f"{value:.3f}" if isinstance(value, float) else str(value), anchor='w', fill=color)
        if not values:
            continue
        for y, v in ((hi_y, high), (lo_y, low)):
            canvas.create_text(left-6, y, text=f'{v:g}', anchor='e', fill='#657586')
            canvas.create_line(left, y, right, y, fill='#e9eef3')
        path = []
        prev = None
        for t, data in rows:
            v = data.get(key, '')
            if key.startswith('tcp_') or key == 'needle_tilt_deg':
                t += data.get('tcp_skew_ms', 0)/1000
            if v == '' or (prev is not None and t-prev > .5):
                if len(path) >= 4:
                    canvas.create_line(*path, fill=color, width=2)
                path = []
            if v != '':
                y = lo_y - (lo_y-hi_y)*(v-low)/(high-low)
                if binary and path:
                    path.extend((x(t), path[-1]))
                path.extend((x(t), y))
            prev = t
        if len(path) >= 4:
            canvas.create_line(*path, fill=color, width=2)
    if not rows:
        canvas.create_text((w+left)/2, h/2, text='Waiting for V7 telemetry', fill='#506277')


class Scope:
    def __init__(self, app):
        self.app = app
        self.win = tk.Toplevel(app.root)
        self.win.title('Syringe • live data and events')
        self.win.geometry('1060x800')
        self.win.protocol('WM_DELETE_WINDOW', self.win.withdraw)
        bar = ttk.Frame(self.win, padding=10)
        bar.pack(fill='x')
        self.state = tk.StringVar()
        ttk.Label(bar, textvariable=self.state).pack(side='left')
        self.view = tk.StringVar(value='Auto')
        ttk.Combobox(bar, textvariable=self.view, values=('Auto', 'Pump', 'TCP', 'Orientation'),
                     state='readonly', width=12).pack(side='right', padx=6)
        self.seconds = tk.StringVar(value='30')
        ttk.Combobox(bar, textvariable=self.seconds, values=('12', '30', '60', '120', '300'),
                     state='readonly', width=5).pack(side='right')
        ttk.Label(bar, text='Window (s)  ').pack(side='right')
        self.freeze = tk.BooleanVar()
        ttk.Checkbutton(bar, variable=self.freeze, text='Freeze view').pack(side='right', padx=12)
        ttk.Button(bar, text='Pump STOP', style='Danger.TButton',
                   command=lambda: app.request_stop(pump_only=True)).pack(side='right')
        self.canvas = tk.Canvas(self.win, bg='white', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, padx=10)
        ttk.Label(self.win, text='Events  •  local time  /  dashed gold lines mark events  /  CSV uses UTC',
                  padding=6).pack(anchor='w')
        self.list = tk.Listbox(self.win, height=7, borderwidth=0, highlightthickness=0)
        self.list.pack(fill='x', padx=10, pady=(0, 10))
        self.previous = None
        self.refresh()

    def refresh(self):
        rec = self.app.rec
        now = rec.plot_time()
        status = 'Live' if time.monotonic()-rec.last < 1 else 'No live data'
        self.state.set(status + (f'   ● Recording   {rec.count:,} samples' if rec.file else '   Preview'))
        if self.win.winfo_viewable() and not self.freeze.get():
            draw(self.canvas, rec.samples, rec.events, now, int(self.seconds.get()), self.view.get())
            last = rec.events[-1] if rec.events else None
            if self.previous != last:
                self.list.delete(0, 'end')
                for t, src, msg in list(rec.events)[-100:][::-1]:
                    self.list.insert('end', f'{datetime.fromtimestamp(t):%H:%M:%S.%f}'[:-3]+f'    {src}    {msg}')
                self.previous = last
        self.win.after(250, self.refresh)
