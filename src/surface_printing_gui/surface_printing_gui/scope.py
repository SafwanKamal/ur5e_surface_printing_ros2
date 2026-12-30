"""Live, aligned strip charts. Freezing the display never stops recording."""
import time
import tkinter as tk
from tkinter import ttk
from datetime import datetime

LANES = [('force_N', 'Force · N', '#007b73'), ('depth_steps', 'Depth · steps', '#3656bc'),
         ('top', 'Top · D12', '#ac551b'), ('bottom', 'Bottom · D11', '#863e91')]


def draw(canvas, points, events, end, seconds):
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
    for i, (key, label, color) in enumerate(LANES):
        hi_y = base*(0, .34, .68, .84)[i]+10
        lo_y = base*(.34, .68, .84, 1)[i]-10
        values = [d[key] for _, d in rows if d[key] != '']
        low, high = (0, 1) if i >= 2 or not values else (min(values), max(values))
        if high == low:
            high += 1
            low -= 1
        canvas.create_text(9, hi_y+4, text=label, anchor='w', fill=color)
        value = values[-1] if rows and rows[-1][1][key] != '' else '—'
        canvas.create_text(9, lo_y-4, text=str(value), anchor='w', fill=color)
        for y, v in ((hi_y, high), (lo_y, low)):
            canvas.create_text(left-6, y, text=f'{v:g}', anchor='e', fill='#657586')
            canvas.create_line(left, y, right, y, fill='#e9eef3')
        path = []
        prev = None
        for t, data in rows:
            v = data[key]
            if v == '' or (prev is not None and t-prev > .5):
                if len(path) >= 4:
                    canvas.create_line(*path, fill=color, width=2)
                path = []
            if v != '':
                y = lo_y - (lo_y-hi_y)*(v-low)/(high-low)
                if i >= 2 and path:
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
        self.win.geometry('980x680')
        self.win.protocol('WM_DELETE_WINDOW', self.win.withdraw)
        bar = ttk.Frame(self.win, padding=10)
        bar.pack(fill='x')
        self.state = tk.StringVar()
        ttk.Label(bar, textvariable=self.state).pack(side='left')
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
        now = time.time()
        status = 'Live' if now-rec.last < 1 else 'No live data'
        self.state.set(status + (f'   ● Recording   {rec.count:,} samples' if rec.file else '   Preview'))
        if self.win.winfo_viewable() and not self.freeze.get():
            draw(self.canvas, rec.samples, rec.events, now, int(self.seconds.get()))
            last = rec.events[-1] if rec.events else None
            if self.previous != last:
                self.list.delete(0, 'end')
                for t, src, msg in list(rec.events)[-100:][::-1]:
                    self.list.insert('end', f'{datetime.fromtimestamp(t):%H:%M:%S.%f}'[:-3]+f'    {src}    {msg}')
                self.previous = last
        self.win.after(250, self.refresh)
