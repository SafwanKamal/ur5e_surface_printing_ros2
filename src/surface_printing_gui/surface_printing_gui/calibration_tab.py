"""Calibration tab: save a workspace centre, then click board squares to send the tip there.

The board is ``cells`` x ``cells`` squares of ``cell_in`` inches (20 x 20 x 1 in by
default) centred on the saved point. Every move uses the normal bounded route:
make_custom_path (lift, travel, descend; needle orientation kept) -> plan_surface_path
-> execute_surface_print check -> execute, always with extrude false. After each move
the live tip is read back and the arrival error is shown on the board.
"""
import json
import math
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from . import board_pdf
from . import workspace as ws
from .commands import auto_duration, custom_capture, execution, plan, read_plan_info
from .tool_config import geometry_print, parse_tf_echo

STEPS = ('capture', 'plan', 'check', 'execute', 'verify')
JOG_STEPS = ('0.5', '1', '2', '5', '10', '25')


class CalibrationTab:
    def __init__(self, app, page):
        self.app = app
        self.board = None
        self.tcp = None           # last live tip (world m)
        self.tcp_time = None
        self.selected = None      # (i, j)
        self.pending = None       # active move description
        self.history = {}         # (i, j) -> arrival report
        self.centre_report = None
        v = app.variables
        self.armed = tk.BooleanVar(value=False)
        self.ask_each = tk.BooleanVar(value=True)

        top = app.columns(page)
        left = app.card(top, 'Workspace centre', 'Jog or freedrive the needle tip to the point that should be '
                        'the CENTRE mark on the paper (touching it), then save it. Optionally jog along the '
                        'board +X edge and save that point to set the board rotation.', column=0, padx=(0, 8))
        self.centre_text = tk.StringVar(value='')
        self.centre_label = ttk.Label(left, textvariable=self.centre_text, justify='left', wraplength=520)
        self.centre_label.grid(row=left.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.tcp_text = tk.StringVar(value='Live tip: not read yet')
        ttk.Label(left, textvariable=self.tcp_text, style='Info.TLabel', justify='left', wraplength=520).grid(
            row=left.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(6, 0))
        app.buttons(left, [('Read live tip', self.read_tcp),
                           ('Save tip as centre', self.save_centre)], primary=('Save tip as centre',))
        app.buttons(left, [('Save tip as +X axis point', self.save_axis), ('Reset rotation', self.reset_yaw),
                           ('Go to centre', self.go_centre)])

        right = app.card(top, 'Moves', 'Moves lift by the clearance, travel, then come down to the chosen height '
                         'above the saved centre height. Nothing is extruded.', column=1, row=0, padx=(8, 0))
        app.field(right, 'cal_height', 'Height above board (mm)', '2', numeric=(0, ws.MAX_HEIGHT_MM))
        app.field(right, 'cal_clearance', 'Travel clearance (mm)', '10', numeric=(0, ws.MAX_CLEARANCE_MM))
        app.field(right, 'cal_speed', 'Move speed (mm/s)', '10', numeric=(0.1, 10))
        app.field(right, 'cal_scale', 'Joint velocity/accel. scaling', '0.1', numeric=(0.0001, 1))
        app.field(right, 'cal_cell', 'Go to square', 'K10', width=8, stretch=False)
        self.armed_box = app.checkbox(right, 'Moves armed: I am watching the robot, the area is clear and I can '
                                      'reach the e-stop', self.armed)
        self.ask_box = app.checkbox(right, 'Ask before each move (always on in physical mode)', self.ask_each)
        app.buttons(right, [('Go to square', self.go_named), ('STOP', self.stop)], primary=('Go to square',))
        self.progress = tk.StringVar(value='')
        ttk.Label(right, textvariable=self.progress, justify='left', wraplength=520).grid(
            row=right.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(4, 0))

        plane = app.card(page, 'Working plane (paper elevation)',
                         'Touch the paper with the calibrated tip near its corners (4 points; 3 is the minimum) '
                         'and capture each. Easy way: Height 5 mm, Go to a corner square, jog Z− in 0.5 mm steps '
                         'until the tip just touches, then Capture touch point. The fitted plane sets the height '
                         'of every square, so moves follow a paper that is not perfectly level.')
        self.plane_points = []
        self.plane_fit = None
        self.plane_text = tk.StringVar(value='')
        self.plane_label = ttk.Label(plane, textvariable=self.plane_text, justify='left', wraplength=1000)
        self.plane_label.grid(row=plane.grid_size()[1], column=0, columnspan=3, sticky='w')
        buttons = app.buttons(plane, [('Capture touch point', self.capture_plane_point),
                                      ('Remove last point', self.remove_plane_point),
                                      ('Save plane', self.save_plane), ('Use level plane', self.clear_plane)],
                              primary=('Capture touch point',))
        self.save_plane_button = buttons[2]

        mid = app.columns(page)
        board_card = app.card(mid, 'Board (click a square to send the tip to its centre)', column=0,
                              padx=(0, 8))
        self.canvas = tk.Canvas(board_card, width=560, height=560, bg='white', highlightthickness=1,
                                highlightbackground=app.palette['border'])
        self.canvas.grid(row=board_card.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.canvas.bind('<Button-1>', self.clicked)
        self.canvas.bind('<Motion>', self.hover)
        self.hover_text = tk.StringVar(value='')
        ttk.Label(board_card, textvariable=self.hover_text, style='Note.TLabel').grid(
            row=board_card.grid_size()[1], column=0, columnspan=3, sticky='w')

        side = ttk.Frame(mid)
        side.grid(row=0, column=1, sticky='nsew', padx=(8, 0))
        side.columnconfigure(0, weight=1)
        jog = app.card(side, 'Jog the tip', 'Small straight moves through the same plan/check route. X/Y follow '
                       'the board axes once a centre is saved (world axes before).')
        app.field(jog, 'cal_jog', 'Step (mm)', '5', choices=JOG_STEPS, width=6, stretch=False)
        pad = ttk.Frame(jog)
        pad.grid(row=jog.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(6, 0))
        for text, row, col, step in (('+Y', 0, 1, (0, 1, 0)), ('−X', 1, 0, (-1, 0, 0)), ('+X', 1, 2, (1, 0, 0)),
                                     ('−Y', 2, 1, (0, -1, 0)), ('Z +', 0, 4, (0, 0, 1)), ('Z −', 2, 4, (0, 0, -1))):
            ttk.Button(pad, text=text, width=5, command=lambda s=step: app.guard(lambda: self.jog(*s))).grid(
                row=row, column=col, padx=2, pady=2)
        ttk.Frame(pad, width=18).grid(row=0, column=3)

        result = app.card(side, 'Arrival check')
        self.result_text = tk.StringVar(value='No moves yet.')
        ttk.Label(result, textvariable=self.result_text, justify='left', wraplength=420).grid(
            row=result.grid_size()[1], column=0, columnspan=3, sticky='w')
        app.buttons(result, [('Clear marks', self.clear_history)])

        printing = app.card(side, 'Printable board', 'Print at 100 % (Actual size). Letter/A4 tile the board over '
                            '6 pages that butt together on grid lines; "single" is one 22 x 22 in sheet for a '
                            'plotter. Check the 5 in scale bar with a ruler.')
        app.field(printing, 'cal_layout', 'Paper', 'letter', choices=board_pdf.LAYOUTS, width=8, stretch=False)
        app.buttons(printing, [('Save printable board (PDF)…', self.export_pdf)])

        v['mode'].trace_add('write', lambda *a: self.mode_changed())
        for key in ('cal_height',):
            v[key].trace_add('write', lambda *a: self.draw())
        self.load()

    # ----------------------------------------------------------------- state
    def mode(self):
        return self.app.get('mode')

    def load(self):
        self.board = ws.load(self.mode())
        self.plane_points = []
        self.history.clear()
        self.selected = None
        self.refresh()

    def mode_changed(self):
        self.armed.set(False)
        self.tcp = None
        self.tcp_text.set('Live tip: not read yet')
        self.load()

    def tool_changed(self):
        return bool(self.board and self.board.tool_print and
                    self.board.tool_print != geometry_print(self.app.get('workspace')))

    def refresh(self):
        b = self.board
        if b is None:
            self.centre_text.set(f'No centre saved for {self.mode()} mode. Read the live tip and save it as the '
                                 'centre to set up the board.')
            self.centre_label.configure(style='Lock.TLabel')
        else:
            when = time.strftime('%Y-%m-%d %H:%M', time.localtime(b.saved_at))
            text = (f'Centre (world, m): x {b.centre_m[0]:.4f}  y {b.centre_m[1]:.4f}  z {b.centre_m[2]:.4f}\n'
                    f'Board {b.cells} x {b.cells} squares of {b.cell_in:g} in ({b.cells * b.cell_in:g} x '
                    f'{b.cells * b.cell_in:g} in), rotation {b.yaw_deg:+.2f}° about Z. Saved {when}.')
            if self.tool_changed():
                text += '\nThe needle changed after this centre was saved: re-save the centre.'
                self.centre_label.configure(style='Lock.TLabel')
            else:
                self.centre_label.configure(style='Ready.TLabel')
            self.centre_text.set(text)
        self.refresh_plane()
        physical = self.mode() == 'physical'
        if physical:
            self.ask_each.set(True)
        self.ask_box.configure(state='disabled' if physical else 'normal')
        self.draw()

    # ------------------------------------------------------------- live tip
    def read_tcp(self, then=None, retries=1):
        """Read world -> probe_tcp once (time-bounded) and call ``then(position)``."""
        def finished(code):
            found = parse_tf_echo(self.app.processes.output('Calibration: read tip'))
            if found is None and retries > 0:
                self.app.root.after(500, lambda: self.app.guard(lambda: self.read_tcp(then, retries - 1)))
                return
            if found is None:
                self.tcp_text.set('Live tip: no world → probe_tcp transform received. Is the robot stack running?')
                self.app.log('Calibration', 'No world -> probe_tcp transform received', tag='error')
                self.fail('could not read the live tip')
                return
            self.tcp, self.tcp_time = tuple(found), time.time()
            text = 'Live tip (world, m): ' + '  '.join(f'{a} {v:.4f}' for a, v in zip('xyz', self.tcp))
            if self.board:
                u, v, _ = self.board.to_local(*self.tcp)
                w = self.tcp[2] - self.board.surface_z(self.tcp[0], self.tcp[1], self.current_tool())
                cell = self.board.cell_at_local(u, v)
                text += (f'\nOn the board: {u * 1000:+.1f} mm, {v * 1000:+.1f} mm from the centre, '
                         f'{w * 1000:+.1f} mm above the paper' + (f' (square {self.board.name(*cell)})' if cell else
                                                           ' (off the board)'))
            self.tcp_text.set(text)
            self.draw()
            if then:
                then(self.tcp)
        self.app.diagnostic_with_callback(
            'Calibration: read tip', ['ros2', 'run', 'tf2_ros', 'tf2_echo', 'world', 'probe_tcp', '-p', '6'],
            4, finished)

    def save_centre(self):
        self.idle_check()

        def save(position):
            if self.board and not messagebox.askyesno(
                    'Replace the workspace centre?',
                    f'Replace the saved {self.mode()} centre with the live tip\n'
                    f'x {position[0]:.4f}  y {position[1]:.4f}  z {position[2]:.4f} m?\n\n'
                    'Arrival marks are cleared and the board rotation is kept.', default='no'):
                return
            yaw = self.board.yaw_deg if self.board else 0.0
            old = self.board
            tool = self.current_tool()
            self.board = ws.Board(position, yaw_deg=yaw, tool_print=tool)
            if old is not None and old.plane_active(tool):
                # Same needle: keep the measured plane, re-expressed about the new centre.
                gx, gy, _ = old.plane
                self.board.plane = (gx, gy, old.surface_z(position[0], position[1]))
                self.board.plane_tool_print, self.board.plane_points = old.plane_tool_print, old.plane_points
            target = ws.save(self.board, self.mode())
            self.history.clear()
            self.app.log('Calibration', f'Workspace centre saved: {[round(v, 4) for v in position]} m ({target})',
                         tag='ok')
            self.refresh()
        self.read_tcp(save)

    def save_axis(self):
        self.idle_check()
        if self.board is None:
            raise ValueError('Save the centre first, then jog along the board +X edge and save the axis point')

        def save(position):
            yaw = ws.yaw_from_points(self.board.centre_m, position)
            if not messagebox.askyesno('Set the board rotation?',
                                       f'Rotate the board to {yaw:+.2f}° about Z so +X points from the centre '
                                       'towards the live tip?', default='no'):
                return
            self.board.yaw_deg = yaw
            ws.save(self.board, self.mode())
            self.history.clear()
            self.app.log('Calibration', f'Board rotation set to {yaw:+.2f}°', tag='ok')
            self.refresh()
        self.guarded_read(save)

    def guarded_read(self, then):
        def wrapped(position):
            try:
                then(position)
            except ValueError as exc:
                messagebox.showerror('Cannot run this step', str(exc))
        self.read_tcp(wrapped)

    def reset_yaw(self):
        if self.board is None:
            raise ValueError('No centre is saved yet')
        self.board.yaw_deg = 0.0
        ws.save(self.board, self.mode())
        self.history.clear()
        self.refresh()

    # --------------------------------------------------------- working plane
    def current_tool(self):
        return geometry_print(self.app.get('workspace'))

    def refresh_plane(self):
        b = self.board
        lines, style = [], 'TLabel'
        if b is None:
            lines.append('Save a centre first.')
        elif b.plane is None:
            lines.append('Plane: level at the centre height (not measured).')
        elif not b.plane_active(self.current_tool()):
            lines.append('Saved plane IGNORED: it was measured with a different needle. Measure it again.')
            style = 'Lock.TLabel'
        else:
            info = b.plane_summary()
            lines.append(f'Plane in use ({len(b.plane_points)} points): tilt {info["tilt_deg"]:.3f}°, '
                         f'paper height varies {info["corner_range_mm"]:.2f} mm between the corners of the full board, '
                         f'{info["centre_offset_mm"]:+.2f} mm at the centre vs the saved centre.')
            style = 'Ready.TLabel'
        self.plane_fit = None
        if self.plane_points:
            lines.append(f'New touch points: {len(self.plane_points)} — ' + '; '.join(
                f'({x:.4f}, {y:.4f}, {z:.4f})' for x, y, z in self.plane_points))
            if b is not None and len(self.plane_points) >= 3:
                try:
                    fit = ws.fit_plane(self.plane_points, b.centre_m[:2])
                    problems = ws.plane_problems(fit)
                    lines.append(f'Fit: tilt {fit["tilt_deg"]:.3f}°, ' + (
                        f'flatness {fit["rms_mm"]:.3f} mm RMS (worst {max(abs(r) for r in fit["residuals_mm"]):.3f} mm), '
                        if fit['points'] > 3 else 'exact through 3 points (add a 4th to check flatness), ') +
                        f'{(fit["plane"][2] - b.centre_m[2]) * 1000:+.2f} mm at the centre vs the saved centre.')
                    lines.extend('• ' + p for p in problems)
                    if not problems:
                        self.plane_fit = fit
                except ValueError as exc:
                    lines.append(str(exc))
        self.plane_text.set('\n'.join(lines))
        self.plane_label.configure(style=style)
        self.save_plane_button.configure(state='normal' if self.plane_fit else 'disabled')

    def capture_plane_point(self):
        self.idle_check()
        self.require_board()

        def add(position):
            if any(math.dist(position[:2], q[:2]) < 0.02 for q in self.plane_points):
                self.app.log('Calibration', 'Point not added: within 20 mm of an earlier touch point', tag='warn')
                return
            self.plane_points.append(tuple(position))
            self.app.log('Calibration', f'Touch point {len(self.plane_points)}: {[round(v, 4) for v in position]} m',
                         tag='ok')
            self.refresh_plane()
        self.read_tcp(add)

    def remove_plane_point(self):
        if not self.plane_points:
            raise ValueError('No touch points captured')
        self.plane_points.pop()
        self.refresh_plane()

    def save_plane(self):
        if self.plane_fit is None:
            raise ValueError('Capture at least 3 well-spread touch points first')
        fit = self.plane_fit
        if not messagebox.askyesno('Use this working plane?',
                                   f'Tilt {fit["tilt_deg"]:.3f}°, from {fit["points"]} points. Every square\'s '
                                   'height will follow this plane.', default='yes'):
            return
        self.board.plane = fit['plane']
        self.board.plane_tool_print = self.current_tool()
        self.board.plane_points = list(self.plane_points)
        ws.save(self.board, self.mode())
        self.plane_points.clear()
        self.history.clear()
        self.app.log('Calibration', f'Working plane saved: tilt {fit["tilt_deg"]:.3f}°, '
                     f'{fit["rms_mm"]:.3f} mm RMS', tag='ok')
        self.refresh()

    def clear_plane(self):
        if self.board is None or self.board.plane is None:
            self.plane_points.clear()
            self.refresh_plane()
            return
        if not messagebox.askyesno('Use a level plane?', 'Forget the measured plane and treat the paper as level '
                                   'at the saved centre height?', default='no'):
            return
        self.board.plane, self.board.plane_points, self.board.plane_tool_print = None, [], ''
        ws.save(self.board, self.mode())
        self.refresh()

    # ----------------------------------------------------------------- moves
    def idle_check(self):
        if self.pending is not None:
            raise ValueError(f'A calibration move is in progress ({self.pending["label"]})')
        if self.app.task is not None:
            raise ValueError(f'“{self.app.task}” is still running')
        if self.app.processes.moving():
            raise ValueError('Wait for robot/pump motion to stop')

    def numbers(self):
        height = ws.checked(self.app.get('cal_height'), 'Height above board (mm)', 0, ws.MAX_HEIGHT_MM)
        clearance = ws.checked(self.app.get('cal_clearance'), 'Travel clearance (mm)', 0, ws.MAX_CLEARANCE_MM)
        speed = ws.checked(self.app.get('cal_speed'), 'Move speed (mm/s)', 0.1, 10)
        return height, clearance, speed

    def require_board(self):
        if self.board is None:
            raise ValueError('Save a workspace centre first (Read live tip, then Save tip as centre)')
        if self.tool_changed():
            raise ValueError('The needle changed after the centre was saved. Re-save the centre with the new tip.')

    def preflight(self):
        self.idle_check()
        s = self.app.session()
        if not self.armed.get():
            raise ValueError('Tick “Moves armed” first')
        if s.simulation and not self.app.mock_isolated.get():
            raise ValueError('Confirm mock isolation on the Session tab')
        self.app.require_tool()
        return s

    def go_named(self):
        self.require_board()
        i, j = self.board.parse(self.app.get('cal_cell'))
        self.go_cell(i, j)

    def go_cell(self, i, j):
        self.require_board()
        height, clearance, speed = self.numbers()
        target = self.board.cell_target(i, j, height, self.current_tool())
        self.selected = (i, j)
        self.draw()
        self.start('square ' + self.board.name(i, j), ws.move_spec(target, clearance), target, speed, (i, j))

    def go_centre(self):
        self.require_board()
        height, clearance, speed = self.numbers()
        target = self.board.centre_target(height, self.current_tool())
        self.start('the centre point', ws.move_spec(target, clearance), target, speed, 'centre')

    def jog(self, sx, sy, sz):
        step = float(self.app.get('cal_jog'))
        dx, dy = (self.board.direction_world(sx * step, sy * step) if self.board else (sx * step, sy * step))
        speed = self.numbers()[2]
        axis = 'X' if sx else 'Y' if sy else 'Z'
        sign = '+' if sx + sy + sz > 0 else '−'
        self.start(f'jog {sign}{axis} {step:g} mm', ws.jog_spec(dx, dy, sz * step), None, min(speed, 5.0), None)

    def start(self, label, spec, target, speed, mark):
        s = self.preflight()
        if self.ask_each.get() or not s.simulation:
            detail = ''
            if target is not None:
                detail = '\nTarget (world, m): ' + '  '.join(f'{v:.4f}' for v in target)
                if self.tcp is not None:
                    detail += f'\nAbout {math.dist(self.tcp, target) * 1000:.0f} mm from the last tip reading'
            if not messagebox.askyesno('Move the robot?', f'{s.mode.upper()} mode: move the needle tip to {label}?'
                                       f'{detail}\n\nThe path is planned and checked first; extrusion is off.',
                                       default='no' if not s.simulation else 'yes'):
                return
        folder = ws.store_dir() / 'calibration'
        folder.mkdir(parents=True, exist_ok=True)
        spec_file = folder / 'move.request.json'
        spec_file.write_text(json.dumps(spec, indent=2))
        self.pending = {'label': label, 'target': target, 'mark': mark, 'session': s, 'speed': speed,
                        'spec': spec_file, 'csv': folder / 'move.csv', 'plan': folder / 'move_plan.yaml',
                        'step': 'capture', 'started': time.time()}
        self.show_step()
        try:
            self.app.run('Calibration: capture', custom_capture(s, spec_file, self.pending['csv']),
                         callback=self.captured, session=s)
        except (ValueError, OSError):
            self.pending = None
            self.show_step()
            raise

    def show_step(self, extra=''):
        p = self.pending
        if p is None:
            self.progress.set(extra)
            return
        marks = []
        for step in STEPS:
            done = STEPS.index(step) < STEPS.index(p['step'])
            marks.append(('✔ ' if done else '▶ ' if step == p['step'] else '· ') + step)
        self.progress.set(f'Moving to {p["label"]}:  ' + '   '.join(marks) + (f'\n{extra}' if extra else ''))

    def fail(self, why):
        if self.pending is None:
            return
        label = self.pending['label']
        self.pending = None
        self.show_step(f'Move to {label} stopped: {why}')
        self.app.log('Calibration', f'Move to {label} stopped: {why}', tag='error')

    def next_step(self, step, name, argv, callback, kind='command'):
        p = self.pending
        p['step'] = step
        self.show_step()
        try:
            self.app.run(name, argv, kind=kind, callback=callback, session=p['session'])
        except (ValueError, OSError) as exc:
            self.fail(str(exc))

    def captured(self, code):
        if self.pending is None:
            return
        if code != 0:
            return self.fail('path capture failed (see the log)')
        p = self.pending
        self.next_step('plan', 'Calibration: plan',
                       plan(p['csv'], p['plan'], 0, p['speed'], self.app.get('cal_scale'),
                            self.app.get('cal_scale'), self.app.get('eef_step')), self.planned)

    def planned(self, code):
        if self.pending is None:
            return
        if code != 0:
            output = ' '.join(self.app.processes.output('Calibration: plan'))
            if 'Incomplete/failed Cartesian path' in output:
                return self.fail('no straight-line path to this target from here (out of reach, a wrist '
                                 'limit or a collision). Try a nearer square, or save the centre closer to the '
                                 'robot so the whole board is reachable.')
            return self.fail('planning failed (see the log)')
        p = self.pending
        info = read_plan_info(p['plan'])
        if info is None:
            return self.fail('the saved plan could not be read')
        p['duration'] = info['duration']
        p['budget'] = auto_duration(info['duration'])
        self.next_step('check', 'Calibration: check', self.execution(False), self.checked)

    def execution(self, execute):
        p = self.pending
        return execution(p['session'], p['plan'], execute, False, execute and not p['session'].simulation,
                         0.001, p['budget'], 5.0)

    def checked(self, code):
        if self.pending is None:
            return
        if code != 0:
            return self.fail('the plan check failed (see the log)')
        p = self.pending
        if not p['session'].simulation:
            if not self.armed.get() or not messagebox.askyesno(
                    'Execute the move?', f'Plan checked: {p["duration"]:.1f} s to {p["label"]}.\n\n'
                    'Execute now on the PHYSICAL robot? Keep a hand on the e-stop.', default='no'):
                return self.fail('not executed (cancelled)')
        self.next_step('execute', 'Calibration: execute', self.execution(True), self.executed, kind='motion')

    def executed(self, code):
        if self.pending is None:
            return
        if code != 0:
            return self.fail('execution did not finish normally (see the log)')
        self.pending['step'] = 'verify'
        self.show_step()
        self.read_tcp(self.verified)

    def verified(self, position):
        p = self.pending
        if p is None:
            return
        self.pending = None
        if p['target'] is None:
            self.show_step(f'Done: {p["label"]}.')
            self.app.log('Calibration', f'Jog finished: {p["label"]}', tag='ok')
            return
        report = ws.arrival_error(p['target'], position, self.board)
        if p['mark'] == 'centre':
            self.centre_report = report
        elif p['mark'] is not None:
            self.history[p['mark']] = report
        bu, bv = report.get('board_mm', report['world_mm'][:2])
        summary = (f'{p["label"]}: arrived {report["total_mm"]:.2f} mm from the target '
                   f'(board X {bu:+.2f}, Y {bv:+.2f}, Z {report["vertical_mm"]:+.2f} mm).')
        self.result_text.set(summary + '\nOn paper: the needle should sit on the small cross in that square, '
                             f'{float(self.app.get("cal_height")):g} mm above it. Measure any offset with a ruler.')
        self.show_step(f'Done in {time.time() - p["started"]:.0f} s. ' + summary)
        self.app.log('Calibration', summary, tag='ok' if report['total_mm'] <= 1.0 else 'warn')
        self.draw()

    def stop(self):
        if self.pending is not None:
            self.pending['step'] = 'execute'
            self.fail('STOP pressed')
        self.app.request_stop()

    def clear_history(self):
        self.history.clear()
        self.centre_report = None
        self.result_text.set('No moves yet.')
        self.draw()

    # ------------------------------------------------------------------ draw
    def geometry(self):
        width = int(self.canvas.cget('width'))
        cells = self.board.cells if self.board else ws.DEFAULT_CELLS
        margin = 26
        cell = (width - 2 * margin) / cells
        return margin, cell, cells

    def cell_box(self, i, j):
        margin, cell, cells = self.geometry()
        x0 = margin + i * cell
        y0 = margin + (cells - 1 - j) * cell
        return x0, y0, x0 + cell, y0 + cell

    def local_to_canvas(self, u, v):
        margin, cell, cells = self.geometry()
        scale = cell / ((self.board.cell_m) if self.board else ws.INCH_M)
        mx, my = self.mark_xy()
        return mx + u * scale, my - v * scale

    def mark_xy(self):
        """Canvas position of the centre mark (the saved centre point)."""
        margin, cell, cells = self.geometry()
        offset = self.board.mark_offset_in if self.board else ws.DEFAULT_MARK_OFFSET_IN
        cell_in = self.board.cell_in if self.board else ws.DEFAULT_CELL_IN
        mid = margin + cells * cell / 2
        return mid + offset[0] / cell_in * cell, mid - offset[1] / cell_in * cell

    def cell_from_xy(self, x, y):
        margin, cell, cells = self.geometry()
        i = math.floor((x - margin) / cell)
        j = cells - 1 - math.floor((y - margin) / cell)
        return (i, j) if 0 <= i < cells and 0 <= j < cells else None

    def draw(self):
        c = self.canvas
        c.delete('all')
        margin, cell, cells = self.geometry()
        p = self.app.palette
        enabled = self.board is not None
        for i in range(cells):
            for j in range(cells):
                x0, y0, x1, y1 = self.cell_box(i, j)
                fill = '#d4d4d8' if (i + j) % 2 == 0 else 'white'
                c.create_rectangle(x0, y0, x1, y1, fill=fill if enabled else '#f1f5f9', outline='#52525b')
                c.create_line((x0 + x1) / 2 - 2, (y0 + y1) / 2, (x0 + x1) / 2 + 3, (y0 + y1) / 2, fill='#3f3f46')
                c.create_line((x0 + x1) / 2, (y0 + y1) / 2 - 2, (x0 + x1) / 2, (y0 + y1) / 2 + 3, fill='#3f3f46')
        size = cells * cell
        c.create_rectangle(margin, margin, margin + size, margin + size, width=2)
        for i in range(cells):
            x = margin + (i + 0.5) * cell
            c.create_text(x, margin - 10, text=ws.column_label(i), font=('TkDefaultFont', 8, 'bold'))
            c.create_text(x, margin + size + 10, text=ws.column_label(i), font=('TkDefaultFont', 8, 'bold'))
        for j in range(cells):
            y = margin + (cells - 0.5 - j) * cell
            c.create_text(margin - 12, y, text=str(j + 1), font=('TkDefaultFont', 8, 'bold'))
            c.create_text(margin + size + 12, y, text=str(j + 1), font=('TkDefaultFont', 8, 'bold'))
        mid = margin + size / 2
        mx, my = self.mark_xy()
        c.create_oval(mx - 7, my - 7, mx + 7, my + 7, width=2)
        c.create_line(mx, my, mx + 3 * cell, my, arrow='last', width=2, fill=p['danger'])
        c.create_line(mx, my, mx, my - 3 * cell, arrow='last', width=2, fill=p['ok'])
        c.create_text(mx + 3 * cell + 4, my - 8, text='+X', fill=p['danger'], font=('TkDefaultFont', 9, 'bold'))
        c.create_text(mx + 14, my - 3 * cell, text='+Y', fill=p['ok'], font=('TkDefaultFont', 9, 'bold'))
        if not enabled:
            c.create_rectangle(mid - 190, mid - 22, mid + 190, mid + 22, fill='white', outline=p['border'])
            c.create_text(mid, mid, text='Save a workspace centre to enable the board', fill=p['muted'],
                          font=('TkDefaultFont', 11, 'bold'))
            return
        for (i, j), report in self.history.items():
            x0, y0, x1, y1 = self.cell_box(i, j)
            colour = p['ok'] if report['total_mm'] <= 1.0 else p['warn'] if report['total_mm'] <= 3 else p['danger']
            c.create_rectangle(x0 + 2, y0 + 2, x1 - 2, y1 - 2, outline=colour, width=3)
            c.create_text((x0 + x1) / 2, y1 - 7, text=f'{report["total_mm"]:.1f}', fill=colour,
                          font=('TkDefaultFont', 7, 'bold'))
        if self.selected:
            x0, y0, x1, y1 = self.cell_box(*self.selected)
            c.create_rectangle(x0 + 1, y0 + 1, x1 - 1, y1 - 1, outline=p['accent'], width=3, dash=(4, 2))
        if self.tcp is not None:
            u, v = self.board.to_local(*self.tcp[:2])
            x, y = self.local_to_canvas(u, v)
            if margin - 8 <= x <= margin + size + 8 and margin - 8 <= y <= margin + size + 8:
                c.create_oval(x - 5, y - 5, x + 5, y + 5, fill=p['accent'], outline='white', width=2)
                c.create_text(x + 8, y - 8, text='tip', anchor='w', fill=p['accent'],
                              font=('TkDefaultFont', 8, 'bold'))

    def hover(self, event):
        cell = self.cell_from_xy(event.x, event.y)
        if cell is None or self.board is None:
            self.hover_text.set('')
            return
        u, v = self.board.cell_centre_local(*cell)
        x, y, z = self.board.to_world(u, v)
        self.hover_text.set(f'{self.board.name(*cell)}: board {u * 1000:+.1f}, {v * 1000:+.1f} mm  →  world '
                            f'x {x:.4f}  y {y:.4f} m')

    def clicked(self, event):
        cell = self.cell_from_xy(event.x, event.y)
        if cell is None:
            return
        self.app.variables['cal_cell'].set(self.board.name(*cell) if self.board else '')
        self.app.guard(lambda: self.go_cell(*cell))

    # ---------------------------------------------------------------- print
    def export_pdf(self):
        layout = self.app.get('cal_layout')
        cells = self.board.cells if self.board else ws.DEFAULT_CELLS
        cell_in = self.board.cell_in if self.board else ws.DEFAULT_CELL_IN
        name = f'calibration_board_{cells * cell_in:g}in_{layout}.pdf'
        filename = filedialog.asksaveasfilename(defaultextension='.pdf', initialfile=name,
                                                filetypes=[('PDF', '*.pdf')])
        if not filename:
            return
        offset = self.board.mark_offset_in if self.board else ws.DEFAULT_MARK_OFFSET_IN
        path, count = board_pdf.write_pdf(filename, layout, cells, cell_in, mark_offset_in=offset)
        self.app.log('Calibration', f'Printable board written: {path} ({count} page{"s" if count > 1 else ""}). '
                     'Print at 100 % / Actual size.', tag='ok')
