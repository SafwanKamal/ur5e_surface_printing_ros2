"""Path designer: parametric shapes, orientation controls and a live preview.

Geometry comes from ``surface_printing.path_builder`` so the preview is exactly
what ``make_custom_path`` writes at the captured nozzle pose.
"""
import json
import math
from pathlib import Path
import sys
import tkinter as tk
from tkinter import ttk

from . import theme
from .commands import custom_capture, number, path


def load_path_builder():
    try:
        from surface_printing import path_builder
        return path_builder
    except ImportError:
        pass
    source = Path(__file__).resolve().parents[2] / 'surface_printing'
    if (source / 'surface_printing' / 'path_builder.py').is_file():
        sys.path.insert(0, str(source))
        from surface_printing import path_builder
        return path_builder
    raise ImportError('surface_printing.path_builder is unavailable; build and source the workspace')


ORIENTATION = (('pd_yaw', 'Yaw about world Z (°)', -180, 180),
               ('pd_pitch_deg', 'Pitch about world Y (°)', -90, 90),
               ('pd_roll', 'Roll about world X (°)', -90, 90))
PRESETS = (('Flat (XY)', ('xy', 0, 0, 0)), ('Upright XZ', ('xz', 0, 0, 0)),
           ('Upright YZ', ('yz', 0, 0, 0)), ('Reset rotation', (None, 0, 0, 0)))


SPACING_FIELDS = {'tube': 'pitch', 'lead_helix': 'pitch', 'spiral': 'pitch',
                  'zigzag': 'row_spacing', 'column_tube': 'column_count'}
MODES = ('Manual', 'Measured D + α', 'Q and Δt + α')
BEAD_DEFAULTS = {'mode': MODES[0], 'alpha': '0.2', 'diameter_mm': '0.5',
                 'flow_mm3_s': '', 'duration_s': ''}


def apply_overlap(spec, inputs):
    """Resolve physical spacing into ordinary generator fields for preview and capture."""
    if inputs['mode'] == MODES[0]:
        return spec
    shape = spec['shape']
    alpha = number(inputs['alpha'], 'Overlap α', 0, 0.99)
    model = {'alpha': alpha}
    if inputs['mode'] == MODES[2]:
        q = number(inputs['flow_mm3_s'], 'Flow Q')
        dt = number(inputs['duration_s'], 'Deposition time Δt')
        if q <= 0 or dt <= 0:
            raise ValueError('Flow Q and deposition time Δt must both be positive')
        diameter = math.cbrt(6 * q * dt / math.pi)
        model.update(flow_mm3_s=q, duration_s=dt)
    else:
        diameter = number(inputs['diameter_mm'], 'Bead diameter D')
    if not math.isfinite(diameter) or diameter <= 0:
        raise ValueError('Bead diameter D must be finite and positive')
    target = diameter * (1 - alpha)
    model.update(diameter_mm=diameter, target_spacing_mm=target)
    result = dict(spec, bead_model=model)
    if shape in ('column_tube', 'lead_helix'):
        result['bead_width'] = diameter
    if shape == 'column_tube':
        result.update(column_count=0, overlap=alpha)
    else:
        result[SPACING_FIELDS[shape]] = target
    return result


class PathDesigner:
    def __init__(self, app, controls, preview):
        self.app = app
        self.pb = load_path_builder()
        self.memory = {}
        self.bead_inputs = {}
        for shape in SPACING_FIELDS:
            fields = {k: tk.StringVar(value=v) for k, v in BEAD_DEFAULTS.items()}
            for var in fields.values():
                var.trace_add('write', self.changed)
            self.bead_inputs[shape] = fields
        self.pending = None
        self.syncing = False
        self.current = None
        self.offsets = []
        self.axes = []
        self.info = {}
        self.error = ''
        v = app.variables
        v.setdefault('shape', tk.StringVar(value='tube'))
        for key, default in (('pd_plane', 'xy'), ('pd_direction', '1'), ('pd_yaw', '0'), ('pd_pitch_deg', '0'),
                             ('pd_roll', '0'), ('pd_waypoints', '5,0,0; 5,5,0; 0,5,1')):
            v.setdefault(key, tk.StringVar(value=default))
        # Shape and parameters.
        top = ttk.Frame(controls)
        top.grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='ew')
        top.columnconfigure(1, weight=1)
        ttk.Label(top, text='Shape').grid(row=0, column=0, sticky='w', padx=(0, 15), pady=3)
        self.shape_box = ttk.Combobox(top, textvariable=v['shape'], values=tuple(self.pb.SHAPES),
                                      state='readonly', width=18)
        self.shape_box.grid(row=0, column=1, sticky='ew', pady=3)
        ttk.Button(top, text='Defaults', style='Small.TButton',
                   command=self.reset_shape).grid(row=0, column=2, padx=(6, 0))
        self.hint = tk.StringVar()
        ttk.Label(top, textvariable=self.hint, style='Note.TLabel', wraplength=480,
                  justify='left').grid(row=1, column=0, columnspan=3, sticky='w', pady=(0, 4))
        self.params = ttk.Frame(controls)
        self.params.grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='ew')
        self.params.columnconfigure(1, weight=1)
        # Orientation.
        ttk.Label(controls, text='Shape orientation (rotates the path about the nozzle tip)',
                  style='Subheading.TLabel', wraplength=480).grid(
            row=controls.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(10, 2))
        orient = ttk.Frame(controls)
        orient.grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='ew')
        orient.columnconfigure(1, weight=1)
        ttk.Label(orient, text='Base plane').grid(row=0, column=0, sticky='w', pady=2)
        ttk.Combobox(orient, textvariable=v['pd_plane'], values=('xy', 'xz', 'yz'), state='readonly',
                     width=6).grid(row=0, column=1, sticky='w', pady=2)
        ttk.Label(orient, text='Mirror (direction)').grid(row=0, column=2, sticky='e', padx=(12, 6))
        ttk.Combobox(orient, textvariable=v['pd_direction'], values=('1', '-1'), state='readonly',
                     width=4).grid(row=0, column=3, sticky='w', pady=2)
        self.scales = {}
        for row, (key, label, low, high) in enumerate(ORIENTATION, start=1):
            ttk.Label(orient, text=label).grid(row=row, column=0, sticky='w', pady=2)
            scale = ttk.Scale(orient, from_=low, to=high, orient='horizontal',
                              command=lambda value, key=key: self.slid(key, value))
            scale.grid(row=row, column=1, columnspan=2, sticky='ew', padx=(0, 8))
            entry = ttk.Entry(orient, textvariable=v[key], width=7)
            entry.grid(row=row, column=3, sticky='w')
            theme.live_validate(entry, v[key], (low, high))
            self.scales[key] = scale
        quick = ttk.Frame(controls)
        quick.grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(4, 0))
        for label, preset in PRESETS:
            ttk.Button(quick, text=label, style='Small.TButton',
                       command=lambda preset=preset: self.apply_preset(*preset)).pack(side='left', padx=(0, 4))
        turns = ttk.Frame(controls)
        turns.grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(4, 0))
        for label, delta in (('Yaw −90°', -90), ('Yaw +90°', 90), ('Yaw 180°', 180)):
            ttk.Button(turns, text=label, style='Small.TButton',
                       command=lambda delta=delta: self.turn(delta)).pack(side='left', padx=(0, 4))
        # Needle orientation relative to the printed surface.
        ttk.Label(controls, text='Needle orientation (relative to the printed surface)',
                  style='Subheading.TLabel', wraplength=480).grid(
            row=controls.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(12, 2))
        for key, default in (('pd_needle_mode', 'captured'), ('pd_needle_tilt_deg', '0'),
                             ('pd_needle_reference', 'travel'), ('pd_needle_azimuth_deg', '0'),
                             ('pd_needle_turn_rate', '10'), ('pd_needle_smoothing_mm', '1')):
            v.setdefault(key, tk.StringVar(value=default))
        needle = ttk.Frame(controls)
        needle.grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='ew')
        needle.columnconfigure(1, weight=1)
        self.needle_rows = {}

        def row(key, label, widget):
            r = needle.grid_size()[1]
            text = ttk.Label(needle, text=label)
            text.grid(row=r, column=0, sticky='w', padx=(0, 15), pady=2)
            widget.grid(row=r, column=1, columnspan=3, sticky='ew', pady=2)
            self.needle_rows[key] = (text, widget)
            return widget
        row('pd_needle_mode', 'Needle', ttk.Combobox(needle, textvariable=v['pd_needle_mode'],
                                                     values=('captured', 'surface'), state='readonly', width=10))
        tilt = ttk.Frame(needle)
        tilt.columnconfigure(0, weight=1)
        self.tilt_scale = ttk.Scale(tilt, from_=-45, to=45, orient='horizontal',
                                    command=lambda value: None if self.syncing else
                                    v['pd_needle_tilt_deg'].set(f'{float(value):.0f}'))
        self.tilt_scale.grid(row=0, column=0, sticky='ew', padx=(0, 8))
        tilt_entry = ttk.Entry(tilt, textvariable=v['pd_needle_tilt_deg'], width=7)
        tilt_entry.grid(row=0, column=1)
        theme.live_validate(tilt_entry, v['pd_needle_tilt_deg'], (-45, 45))
        row('pd_needle_tilt_deg', 'Tilt from perpendicular (°)', tilt)
        row('pd_needle_reference', 'Tilt toward', ttk.Combobox(
            needle, textvariable=v['pd_needle_reference'], values=('travel', 'side', 'fixed'),
            state='readonly', width=10))
        for key, label, bounds in (('pd_needle_azimuth_deg', 'Fixed direction in surface (°)', (-360, 360)),
                                   ('pd_needle_turn_rate', 'Max turn rate (°/mm)', (1, 90)),
                                   ('pd_needle_smoothing_mm', 'Travel smoothing (mm)', (0, 50))):
            entry = ttk.Entry(needle, textvariable=v[key], width=10)
            theme.live_validate(entry, v[key], bounds)
            row(key, label, entry)
        self.needle_hint = tk.StringVar(value='')
        ttk.Label(controls, textvariable=self.needle_hint, style='Note.TLabel', wraplength=480,
                  justify='left').grid(row=controls.grid_size()[1], column=0, columnspan=3, sticky='w')
        # Preview: summary first so it stays visible, then the drawing.
        self.stats = tk.StringVar(value='')
        ttk.Label(preview, textvariable=self.stats, wraplength=520, justify='left',
                  style='Info.TLabel').grid(row=preview.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.problem = tk.StringVar(value='')
        ttk.Label(preview, textvariable=self.problem, wraplength=520, justify='left',
                  style='Warn.TLabel').grid(row=preview.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.canvas = tk.Canvas(preview, bg=theme.PALETTE['log_bg'], highlightthickness=0, height=250)
        self.canvas.grid(row=preview.grid_size()[1], column=0, columnspan=3, sticky='nsew', pady=(6, 6))
        preview.columnconfigure(1, weight=1)
        self.canvas.bind('<Configure>', lambda event: self.draw())
        for key in ('shape', 'pd_plane', 'pd_direction', 'pd_waypoints') + tuple(k for k, *_ in ORIENTATION) + (
                'pd_needle_mode', 'pd_needle_tilt_deg', 'pd_needle_reference', 'pd_needle_azimuth_deg',
                'pd_needle_turn_rate', 'pd_needle_smoothing_mm'):
            v[key].trace_add('write', self.changed)
        v['pd_needle_tilt_deg'].trace_add('write', lambda *a: self.sync_tilt())
        for key, *_ in ORIENTATION:
            v[key].trace_add('write', lambda *a, key=key: self.sync_scale(key))
        self.waypoint_row = None
        self.shape_changed()

    # --------------------------------------------------------------- params
    def fields(self, shape):
        return self.pb.SHAPES[shape] + self.pb.COMMON

    def shape_changed(self):
        shape = self.app.get('shape')
        if shape not in self.pb.SHAPES:
            self.app.variables['shape'].set('tube')
            return
        if self.current and self.current != shape:
            self.memory[self.current] = {name: self.app.get('pd_' + name) for name, *_ in self.fields(self.current)}
        defaults = self.pb.defaults(shape)
        stored = self.memory.get(shape, {})
        for child in self.params.winfo_children():
            child.destroy()
        hidden = set()
        if shape in SPACING_FIELDS:
            inputs = self.bead_inputs[shape]
            mode = inputs['mode'].get()
            ttk.Label(self.params, text='Bead spacing').grid(row=0, column=0, sticky='w')
            selector = ttk.Combobox(self.params, textvariable=inputs['mode'], values=MODES,
                                    state='readonly', width=20)
            selector.grid(row=0, column=1, sticky='ew', pady=3)
            selector.bind('<<ComboboxSelected>>', lambda _: self.shape_changed())
            if mode != MODES[0]:
                hidden = {SPACING_FIELDS[shape], 'bead_width', 'overlap'}
                rows = [('alpha', 'Overlap α (0–0.99)', 0.99)]
                if mode == MODES[1]:
                    rows.append(('diameter_mm', 'Bead diameter D (mm)', None))
                else:
                    rows.extend([('flow_mm3_s', 'Flow Q (mm³/s)', None),
                                 ('duration_s', 'Time per bead Δt (s)', None)])
                for row, (key, label, high) in enumerate(rows, 1):
                    ttk.Label(self.params, text=label).grid(row=row, column=0, sticky='w', padx=(0, 15))
                    entry = ttk.Entry(self.params, textvariable=inputs[key], width=18)
                    entry.grid(row=row, column=1, sticky='ew', pady=3)
                    theme.live_validate(entry, inputs[key], (0, high))
                target = {'zigzag': 'row spacing', 'column_tube': 'automatic column spacing'}.get(shape, 'pitch')
                ttk.Label(self.params, text=f'S = D × (1 − α) sets {target}. Point spacing controls resolution.',
                          style='Note.TLabel', wraplength=420).grid(row=len(rows)+1, column=0,
                                                                    columnspan=2, sticky='w')
        for name, _default, low, high, whole in self.fields(shape):
            key = 'pd_' + name
            value = stored.get(name, f'{defaults[name]:g}')
            if key not in self.app.variables:
                self.app.variables[key] = tk.StringVar(value=value)
                self.app.variables[key].trace_add('write', self.changed)
            elif self.current != shape:
                self.app.variables[key].set(value)
            if name in hidden:
                continue
            row = self.params.grid_size()[1]
            ttk.Label(self.params, text=self.pb.LABELS.get(name, name)).grid(row=row, column=0, sticky='w',
                                                                         padx=(0, 15), pady=3)
            entry = ttk.Entry(self.params, textvariable=self.app.variables[key], width=18)
            entry.grid(row=row, column=1, sticky='ew', pady=3)
            theme.live_validate(entry, self.app.variables[key], (low, high, whole))
        if shape == 'waypoints':
            row = self.params.grid_size()[1]
            ttk.Label(self.params, text='Waypoints u,v,w (mm)').grid(row=row, column=0, sticky='w', pady=3)
            ttk.Entry(self.params, textvariable=self.app.variables['pd_waypoints']).grid(
                row=row, column=1, sticky='ew', pady=3)
        self.current = shape
        self.hint.set(self.pb.HINTS.get(shape, ''))
        self.schedule()

    def reset_shape(self):
        shape = self.app.get('shape')
        self.memory.pop(shape, None)
        if shape in self.bead_inputs:
            for key, default in BEAD_DEFAULTS.items():
                self.bead_inputs[shape][key].set(default)
            self.shape_changed()
        for name, *_ in self.fields(shape):
            self.app.variables['pd_' + name].set(f'{self.pb.defaults(shape)[name]:g}')

    def changed(self, *args):
        if args and args[0] == str(self.app.variables['shape']):
            self.shape_changed()
            return
        self.schedule()

    def schedule(self):
        if self.pending is not None:
            try:
                self.app.root.after_cancel(self.pending)
            except tk.TclError:
                pass
        self.pending = self.app.root.after(150, self.refresh)

    # ----------------------------------------------------------- orientation
    def slid(self, key, value):
        if self.syncing:
            return
        self.app.variables[key].set(f'{float(value):.0f}')

    def sync_scale(self, key):
        try:
            value = float(self.app.get(key))
        except ValueError:
            return
        self.syncing = True
        try:
            self.scales[key].set(value)
        finally:
            self.syncing = False

    def apply_preset(self, plane, yaw, pitch, roll):
        if plane:
            self.app.variables['pd_plane'].set(plane)
        for key, value in zip(('pd_yaw', 'pd_pitch_deg', 'pd_roll'), (yaw, pitch, roll)):
            self.app.variables[key].set(str(value))

    def turn(self, delta):
        try:
            yaw = float(self.app.get('pd_yaw'))
        except ValueError:
            yaw = 0.0
        yaw = (yaw + delta + 180) % 360 - 180
        self.app.variables['pd_yaw'].set(f'{yaw:g}')

    # ------------------------------------------------------------ spec/build
    def sync_tilt(self):
        try:
            value = float(self.app.get('pd_needle_tilt_deg'))
        except ValueError:
            return
        self.syncing = True
        try:
            self.tilt_scale.set(value)
        finally:
            self.syncing = False

    def show_needle_rows(self):
        mode = self.app.get('pd_needle_mode')
        reference = self.app.get('pd_needle_reference')
        for key, widgets in self.needle_rows.items():
            visible = key == 'pd_needle_mode' or (mode == 'surface' and (
                key != 'pd_needle_azimuth_deg' or reference == 'fixed'))
            for widget in widgets:
                widget.grid() if visible else widget.grid_remove()
        self.needle_hint.set(
            'The needle keeps the orientation it has when you click Generate.' if mode != 'surface' else
            'Tilt 0 = perpendicular to the surface. travel: + leans the tip ahead (push), − behind (drag); '
            'side: + to the left of travel; fixed: toward the set direction (0° = design u axis). The path '
            'starts at the captured orientation and turns no faster than the turn rate, so the first mm print '
            'while the needle settles. Roll about the needle is kept.')

    def spec(self):
        shape = self.app.get('shape')
        spec = {'shape': shape, 'plane': self.app.get('pd_plane'), 'direction': self.app.get('pd_direction'),
                'yaw': self.app.get('pd_yaw'), 'pitch_deg': self.app.get('pd_pitch_deg'),
                'roll': self.app.get('pd_roll'), 'waypoints': self.app.get('pd_waypoints'),
                'needle_mode': self.app.get('pd_needle_mode'),
                'needle_tilt_deg': self.app.get('pd_needle_tilt_deg'),
                'needle_reference': self.app.get('pd_needle_reference'),
                'needle_azimuth_deg': self.app.get('pd_needle_azimuth_deg'),
                'needle_turn_rate': self.app.get('pd_needle_turn_rate'),
                'needle_smoothing_mm': self.app.get('pd_needle_smoothing_mm')}
        for name, *_ in self.fields(shape):
            spec[name] = self.app.get('pd_' + name)
        if shape in self.bead_inputs:
            return apply_overlap(spec, {k: v.get() for k, v in self.bead_inputs[shape].items()})
        return spec

    def refresh(self):
        self.pending = None
        self.show_needle_rows()
        self.axes = []
        try:
            spec = self.spec()
            self.offsets, _, self.info = self.pb.build(spec)
            if 'bead_model' in spec:
                self.info['bead_model'] = spec['bead_model']
            # Preview assumes the nozzle starts pointing straight down.
            _, needle = self.pb.needle_orientations(spec, self.offsets, self.pb.DOWN)
            self.axes = needle.pop('needle_axes', [])
            self.info.update(needle)
            self.error = ''
        except (ValueError, ZeroDivisionError, OverflowError) as exc:
            self.offsets, self.info, self.error = [], {}, str(exc)
        self.update_stats()
        self.draw()

    def update_stats(self):
        if self.error:
            self.stats.set('')
            self.problem.set('Cannot generate: ' + self.error)
            return
        info = self.info
        ext = info['extent_mm']
        try:
            speed = number(self.app.get('speed'), 'TCP speed', 0.1, 10)
            timing = f' · ≈{info["length_mm"] / speed:.0f} s at {speed:g} mm/s'
        except (ValueError, KeyError):
            timing = ''
        extra = ''
        if 'column_count' in info:
            extra = f' · {info["column_count"]} columns, {info["center_spacing_mm"]:.3f} mm apart'
        elif 'turns' in info:
            extra = f' · {info["turns"]:.1f} turns'
        elif 'rows' in info:
            extra = f' · {info["rows"]} rows'
        if 'bead_model' in info:
            model = info['bead_model']
            d = model['diameter_mm']
            extra += f'\nα {model["alpha"]:g} · D {d:.4g} mm · target S {model["target_spacing_mm"]:.4g} mm'
            if 'center_spacing_mm' in info:
                extra += f' · achieved α {1 - info["center_spacing_mm"] / d:.4f}'
        needle = ''
        if info.get('needle_mode') == 'surface':
            settle = info.get('needle_settle_mm')
            needle = (f'\nNeedle {float(self.app.get("pd_needle_tilt_deg")):g}° from perpendicular '
                      f'({self.app.get("pd_needle_reference")}); turns up to {info["needle_max_turn_deg"]:.0f}° '
                      + (f'and reaches the set angle after {settle:.1f} mm' if settle is not None
                         else 'and never fully reaches the set angle (raise the turn rate)'))
        self.stats.set(f'{info["points"]} points · {info["length_mm"]:.1f} mm path{timing}{extra}\n'
                       f'Extent X {ext[0]:.1f} × Y {ext[1]:.1f} × Z {ext[2]:.1f} mm from the tip{needle}')
        notes = []
        if info.get('needs_downward') and info.get('needle_mode') != 'surface':
            notes.append('Path leaves the print plane: capture needs the nozzle within 15° of downward.')
        if info.get('needle_mode') == 'surface':
            notes.append('Needle preview assumes the nozzle starts pointing straight down; the real path starts '
                         'from the orientation captured at Generate.')
        if info['min_mm'][2] < -0.05:
            notes.append(f'Path goes {-info["min_mm"][2]:.1f} mm BELOW the tip; check table/part clearance.')
        self.problem.set(' '.join(notes))

    def summary(self):
        try:
            spec = self.spec()
        except ValueError as exc:
            return f'Invalid bead settings: {exc}'
        dims = ', '.join(f'{name} {spec[name]}' for name, *_ in self.pb.SHAPES.get(spec['shape'], ())[:3])
        rotation = f'plane {spec["plane"]}, yaw {spec["yaw"]}°, pitch {spec["pitch_deg"]}°, roll {spec["roll"]}°'
        state = f'{self.info.get("points", 0)} pts, {self.info.get("length_mm", 0):.1f} mm' if not self.error \
            else 'invalid: ' + self.error
        return f'{spec["shape"]} ({dims})\n{rotation}\n{state}'

    # --------------------------------------------------------------- capture
    def generate(self):
        spec = self.spec()
        self.pb.build(spec)  # surface design errors before contacting ROS
        output = path(self.app.get('world_csv'), 'World-meter path CSV')
        spec_file = Path(output).with_name(Path(output).stem + '.request.json')
        spec_file.write_text(json.dumps(spec, indent=2))
        argv = custom_capture(self.app.session(), spec_file, output)
        self.app.invalidate()
        self.app.run('Capture path', argv)

    # ------------------------------------------------------------------ draw
    def draw(self):
        c = self.canvas
        c.delete('all')
        width, height = max(c.winfo_width(), 60), max(c.winfo_height(), 60)
        fg, muted = theme.PALETTE['log_fg'], '#94a3b8'
        if self.error or not self.offsets:
            c.create_text(width / 2, height / 2, text=self.error or 'No path', fill=theme.PALETTE['log_error'],
                          width=width - 40)
            return
        pts = self.offsets
        stride = max(1, len(pts) // 2500)
        sample = pts[::stride] + ([pts[-1]] if (len(pts) - 1) % stride else [])
        yaw, elev = math.radians(-35), math.radians(25)

        def iso(p):
            x, y, z = p
            u = x * math.cos(yaw) - y * math.sin(yaw)
            d = x * math.sin(yaw) + y * math.cos(yaw)
            return u, z * math.cos(elev) + d * math.sin(elev)
        views = (('TOP · X / Y', lambda p: (p[0], p[1])), ('SIDE · X / Z', lambda p: (p[0], p[2])),
                 ('3D', iso))
        panel = width / 3
        for index, (title, project) in enumerate(views):
            left, top, right, bottom = index * panel + 14, 30, (index + 1) * panel - 10, height - 26
            flat = [project(p) for p in sample]
            bounds = list(flat)
            if index == 2:
                size = max(max(abs(v) for p in sample for v in p), 1.0)
                bounds += [project(tuple(a * size * 0.25 for a in axis))
                           for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
            xs, ys = [q[0] for q in bounds], [q[1] for q in bounds]
            span = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
            scale = 0.9 * min(right - left, bottom - top) / span
            cx, cy = (left + right) / 2, (top + bottom) / 2
            mx, my = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2

            def screen(q):
                return cx + (q[0] - mx) * scale, cy - (q[1] - my) * scale
            c.create_text(left, 14, text=title, fill=fg, anchor='w', font=theme.font(9, 'bold'))
            if index == 2:
                origin = screen(iso((0, 0, 0)))
                for axis, colour, label in (((1, 0, 0), '#f87171', 'X'), ((0, 1, 0), '#4ade80', 'Y'),
                                            ((0, 0, 1), '#60a5fa', 'Z')):
                    tip = screen(iso(tuple(a * size * 0.25 for a in axis)))
                    c.create_line(*origin, *tip, fill=colour, arrow='last', width=1)
                    c.create_text(*tip, text=label, fill=colour, anchor='sw', font=theme.font(8))
            coords = [v for q in flat for v in screen(q)]
            if len(coords) >= 4:
                c.create_line(*coords, fill='#fb923c', width=2)
            if self.axes and self.info.get('needle_mode') == 'surface':
                # Needle bodies (tip on the path, body opposite the tool +Z axis).
                length = span * 0.12
                every = max(1, len(pts) // 14)
                for i in range(0, len(pts), every):
                    tip, axis = pts[i], self.axes[i]
                    body = tuple(t - a * length for t, a in zip(tip, axis))
                    c.create_line(*screen(project(tip)), *screen(project(body)), fill='#a5b4fc', width=1)
            sx, sy = screen(flat[0])
            ex, ey = screen(flat[-1])
            c.create_oval(ex - 4, ey - 4, ex + 4, ey + 4, fill='#f87171', outline='')
            c.create_oval(sx - 5, sy - 5, sx + 5, sy + 5, fill='#34d399', outline='white')
            if index < 2:
                c.create_text(left, height - 12, text=f'{span:.1f} mm span', fill=muted, anchor='w',
                              font=theme.font(8))
        c.create_text(width - 10, height - 12, text='● start = nozzle tip   ● end', fill=muted, anchor='e',
                      font=theme.font(8))
