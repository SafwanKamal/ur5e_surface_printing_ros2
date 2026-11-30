"""Tool tab: change the needle/TCP and confirm the measured tool, inside the GUI.

Flow: preview a needle (preset, extension or flange-to-tip distance) -> apply
(writes printing_tool.yaml with calibrated: false and a backup) -> restart the
robot stack so it loads the new TCP -> check the live tool0 -> probe_tcp TF
against the file -> tick the measured-tip box -> confirm (calibrated: true).
"""
import time
import tkinter as tk
from tkinter import messagebox, ttk

from . import tcp_calibration as pivot
from . import theme
from . import tool_config as tc
from .commands import bounded


class ToolTab:
    def __init__(self, app, page):
        self.app = app
        self.config = None
        self.result = None
        self.live_tip = None
        self.live_checked_mtime = None
        self.last_backup = None
        self.relaunch = False
        v = app.variables
        v.setdefault('tool_preset', tk.StringVar(value=tc.PRIMARY_PRESET))
        v.setdefault('tool_mode', tk.StringVar(value='flange'))
        v.setdefault('tool_value', tk.StringVar(value='108'))
        v.setdefault('tool_preset_name', tk.StringVar(value=''))
        self.measured = tk.BooleanVar(value=False)

        cols = app.columns(page)
        now = app.card(cols, 'Current tool (printing_tool.yaml)', column=0, padx=(0, 8))
        self.current = tk.StringVar(value='')
        ttk.Label(now, textvariable=self.current, justify='left', style='Info.TLabel', wraplength=520).grid(
            row=now.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.state = tk.StringVar(value='')
        self.state_label = ttk.Label(now, textvariable=self.state, justify='left', wraplength=520)
        self.state_label.grid(row=now.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(6, 0))
        self.file_note = tk.StringVar(value='')
        ttk.Label(now, textvariable=self.file_note, style='Note.TLabel', wraplength=520, justify='left').grid(
            row=now.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(6, 0))
        self.rebuild_button = ttk.Button(now, text='Rebuild tool package (ur5e_toolheads)', style='Small.TButton',
                                         command=lambda: app.guard(self.rebuild))
        self.rebuild_button.grid(row=now.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(4, 0))
        self.rebuild_button.grid_remove()

        change = app.card(cols, 'Change the needle', 'Preview first. Applying writes the file with '
                          'calibrated: false (physical runs lock until you confirm below) and keeps a backup.',
                          column=1, row=0, padx=(8, 0))
        app.field(change, 'tool_preset', 'Preset', tc.PRIMARY_PRESET, choices=tuple(tc.presets()))
        self.preset_box = app.entries['tool_preset']
        app.field(change, 'tool_mode', 'Set by', 'flange', choices=('flange', 'length'))
        app.field(change, 'tool_value', 'Value (mm)', '108', numeric=(0, 300))
        ttk.Label(change, text='flange = axial flange-to-tip distance (keeps the CAD sideways offset); '
                  'length = outlet-to-tip needle extension.', style='Note.TLabel', wraplength=520,
                  justify='left').grid(row=change.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.preview_text = tk.StringVar(value='')
        ttk.Label(change, textvariable=self.preview_text, justify='left', wraplength=520,
                  style='Info.TLabel').grid(row=change.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(6, 0))
        self.apply_buttons = app.buttons(change, [('Apply new needle', self.apply), ('Undo last change', self.undo)],
                                         primary=('Apply new needle',))
        save = ttk.Frame(change)
        save.grid(row=change.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(4, 0))
        ttk.Entry(save, textvariable=v['tool_preset_name'], width=22).pack(side='left')
        ttk.Button(save, text='Save as preset', style='Small.TButton',
                   command=lambda: app.guard(self.save_preset)).pack(side='left', padx=6)

        confirm = app.card(page, 'Confirm the tool (required before physical runs)',
                           'After a needle change: restart the robot stack so it loads the new TCP, check the '
                           'live TF against the file, measure the real tip (jog it to a known point and compare '
                           'with the probe_tcp marker in RViz), then confirm.')
        self.steps = tk.StringVar(value='')
        ttk.Label(confirm, textvariable=self.steps, justify='left', wraplength=1000).grid(
            row=confirm.grid_size()[1], column=0, columnspan=3, sticky='w')
        app.buttons(confirm, [('Restart robot stack', self.restart_stack),
                              ('Check live TCP', self.check_live),
                              ('Inspect tool0 > tip TF', lambda: app.diagnostic(
                                  'TCP transform', ['ros2', 'run', 'tf2_ros', 'tf2_echo', 'tool0', 'probe_tcp'], 6))])
        app.checkbox(confirm, 'I measured the physical needle tip and it matches the probe_tcp marker in RViz '
                     '(within about 1 mm)', self.measured)
        self.confirm_button = app.buttons(confirm, [('Confirm tool calibrated', self.confirm)],
                                          primary=('Confirm tool calibrated',))[0]

        self.pivot_poses = []
        self.vertical_q = None
        self.pivot_result = None
        self.pivot_proposal = None
        self.use_axis = tk.BooleanVar(value=False)
        meas = app.card(page, 'Measure the TCP by pivoting (optional, replaces CAD/needle-length values)',
                        'Put the needle tip on one fixed point (e.g. the board centre cross) and keep it there. '
                        'Capture a pose, re-orient the tool around the tip (freedrive), capture again: at least '
                        f'{pivot.MIN_POSES} poses, tilted ≥ {pivot.MIN_SPREAD_DEG:g}° apart in different directions. '
                        'This measures the tip position. For the needle DIRECTION (optional) point the needle '
                        'straight down and use “Capture needle-vertical pose”.')
        self.pivot_text = tk.StringVar(value='No poses captured.')
        self.pivot_label = ttk.Label(meas, textvariable=self.pivot_text, justify='left', wraplength=1000)
        self.pivot_label.grid(row=meas.grid_size()[1], column=0, columnspan=3, sticky='w')
        app.buttons(meas, [('Capture pivot pose', self.capture_pivot),
                           ('Capture needle-vertical pose', self.capture_vertical),
                           ('Remove last pose', self.remove_pivot), ('Clear poses', self.clear_pivot)],
                    primary=('Capture pivot pose',))
        app.checkbox(meas, 'Also apply the measured needle direction (only if the vertical pose was carefully '
                     'aligned)', self.use_axis)
        self.pivot_apply = app.buttons(meas, [('Apply measured TCP', self.apply_pivot)],
                                       primary=('Apply measured TCP',))[0]
        self.pivot_apply.configure(state='disabled')

        v['tool_preset'].trace_add('write', self.preset_chosen)
        for key in ('tool_mode', 'tool_value'):
            v[key].trace_add('write', lambda *a: self.update_preview())
        self.measured.trace_add('write', lambda *a: self.refresh())
        self.reload()
        self.preset_chosen()

    # ----------------------------------------------------------------- state
    def mtime(self):
        try:
            return tc.tool_path(self.app.get('workspace')).stat().st_mtime
        except OSError:
            return None

    def reload(self):
        try:
            self.config = tc.load(self.app.get('workspace'))
            info = tc.describe(self.config)
            self.current.set(f'Needle extension {info["needle_length_mm"]:.2f} mm\n'
                             f'Flange-to-tip {info["flange_to_tip_mm"]:.2f} mm, sideways offset '
                             f'{info["sideways_mm"]:.2f} mm\n'
                             f'tcp_xyz (m) {", ".join(f"{x:.5f}" for x in info["tcp_xyz"])}')
        except (ValueError, OSError, KeyError, TypeError, ImportError) as exc:
            self.config = None
            self.current.set('Cannot read the tool configuration: ' + str(exc))
        self.refresh()
        self.update_preview()

    def calibrated(self):
        return bool(self.config and self.config.get('calibrated') is True)

    def stack_outdated(self):
        """True when the running stack loaded different tool geometry than the file now holds.

        Only geometry counts: confirming (calibrated: true) needs no restart, because
        the executor reads that flag from the file at run time.
        """
        loaded = getattr(self.app, 'stack_tool_print', None)
        return bool('Robot stack' in self.app.processes.jobs and loaded
                    and loaded != tc.geometry_print(self.app.get('workspace')))

    def live_matches(self):
        if self.live_tip is None or self.config is None or self.live_checked_mtime != self.mtime():
            return False
        import math
        return math.dist(self.live_tip, tc.tip_in_tool0(self.config)) * 1000 <= 0.5

    def refresh(self):
        workspace = self.app.get('workspace')
        if self.config is None:
            self.state.set('')
            return
        if self.calibrated():
            self.state.set('CONFIRMED: calibrated: true. Physical runs are allowed.')
            self.state_label.configure(style='Ready.TLabel')
        else:
            self.state.set('NOT CONFIRMED: calibrated: false. Physical capture, preflight and execution stay '
                           'locked until you confirm below. Mock mode is unaffected.')
            self.state_label.configure(style='Lock.TLabel')
        linked = tc.install_is_linked(workspace)
        self.file_note.set(f'File: {tc.tool_path(workspace)}\n' + (
            'Installed copy is linked to this file (symlink install): no rebuild needed, restart the stack.'
            if linked else 'Installed copy is NOT linked to this file: rebuild ur5e_toolheads after a change.'))
        if linked:
            self.rebuild_button.grid_remove()
        else:
            self.rebuild_button.grid()
        running = 'Robot stack' in self.app.processes.jobs
        lines = []
        lines.append(('✔' if not self.stack_outdated() and running else '•') + ' 1. Robot stack ' + (
            'running with the current file' if running and not self.stack_outdated() else
            'started BEFORE the last tool change: restart it' if running else 'not running: launch it'))
        lines.append(('✔' if self.live_matches() else '•') + ' 2. Live tool0 → probe_tcp ' + (
            'matches the file' if self.live_matches() else
            ('does NOT match the file' if self.live_tip is not None and self.live_checked_mtime == self.mtime()
             else 'not checked since the last change')))
        lines.append(('✔' if self.measured.get() else '•') + ' 3. Physical tip measured')
        self.steps.set('\n'.join(lines))
        ready = (not self.calibrated() and self.live_matches() and self.measured.get()
                 and not self.stack_outdated())
        self.confirm_button.configure(state='normal' if ready else 'disabled')

    # ----------------------------------------------------------------- change
    def preset_chosen(self, *args):
        value = tc.presets().get(self.app.get('tool_preset'))
        if not value:
            return
        mode = 'flange' if 'flange' in value else 'length'
        self.app.variables['tool_mode'].set(mode)
        self.app.variables['tool_value'].set(f'{value[mode]:g}')

    def requested(self):
        value = float(self.app.get('tool_value'))
        return (None, value) if self.app.get('tool_mode') == 'flange' else (value, None)

    def update_preview(self):
        self.result = None
        if self.config is None:
            self.preview_text.set('')
            return
        try:
            length, flange = self.requested()
            self.result = tc.preview(self.config, length_mm=length, flange_mm=flange)
        except (ValueError, KeyError, TypeError, ImportError) as exc:
            self.preview_text.set('Cannot use this value: ' + str(exc))
            return
        r = self.result
        shift = r['shift_mm']
        self.preview_text.set(f'New needle extension {r["needle_length_mm"]:.3f} mm\n'
                              f'Flange-to-tip {r["flange_to_tip_mm"]:.2f} mm (tip moves '
                              f'{shift[2]:+.2f} mm along the tool axis, {shift[0]:+.2f} / {shift[1]:+.2f} mm sideways)')

    def apply(self):
        if self.app.processes.moving():
            raise ValueError('Stop robot/pump motion before changing the tool')
        if self.result is None:
            raise ValueError('Enter a valid needle value first')
        r = self.result
        if not messagebox.askyesno(
                'Apply new needle?',
                f'Write needle extension {r["needle_length_mm"]:.3f} mm '
                f'(flange-to-tip {r["flange_to_tip_mm"]:.2f} mm) to printing_tool.yaml?\n\n'
                'This sets calibrated: false. Physical runs stay locked until you restart the robot stack, '
                'check the live TCP and confirm the measured tip on this tab.', default='no'):
            return
        self.last_backup = tc.apply(self.app.get('workspace'), r)
        self.live_tip = None
        self.measured.set(False)
        self.app.invalidate()
        self.app.log('Tool', f'Needle set to {r["needle_length_mm"]:.3f} mm (flange-to-tip '
                     f'{r["flange_to_tip_mm"]:.2f} mm); calibrated: false. Backup: {self.last_backup}', tag='warn')
        self.reload()

    def undo(self):
        if not self.last_backup:
            raise ValueError('No tool change has been made in this session')
        if self.app.processes.moving():
            raise ValueError('Stop robot/pump motion before changing the tool')
        if not messagebox.askyesno('Undo tool change?', f'Restore printing_tool.yaml from\n{self.last_backup}?',
                                   default='no'):
            return
        tc.tool_path(self.app.get('workspace')).write_bytes(self.last_backup.read_bytes())
        self.app.log('Tool', f'Restored printing_tool.yaml from {self.last_backup}; restart the robot stack.',
                     tag='warn')
        self.last_backup = None
        self.live_tip = None
        self.app.invalidate()
        self.reload()

    def save_preset(self):
        length, flange = self.requested()
        tc.save_preset(self.app.get('tool_preset_name'),
                       {'flange': flange} if flange is not None else {'length': length})
        self.preset_box.configure(values=tuple(tc.presets()))
        self.app.variables['tool_preset'].set(self.app.get('tool_preset_name').strip())
        self.app.log('Tool', f'Saved preset "{self.app.get("tool_preset_name").strip()}"')

    def rebuild(self):
        self.app.run('Rebuild tool package', ['colcon', 'build', '--symlink-install', '--packages-select',
                                              'ur5e_toolheads'], callback=lambda code: self.reload())

    # ---------------------------------------------------------------- confirm
    def restart_stack(self):
        if self.app.processes.moving():
            raise ValueError('Stop robot/pump motion before restarting the robot stack')
        if 'Robot stack' not in self.app.processes.jobs:
            self.app.launch_stack()
            return
        if not messagebox.askyesno('Restart robot stack?', 'Interrupt the robot stack and launch it again so it '
                                   'loads the current printing_tool.yaml? Confirm the robot and pump are stopped.',
                                   default='no'):
            return
        self.relaunch = True
        self.app.invalidate()
        self.app.processes.interrupt('Robot stack')
        self.app.log('Tool', 'Restarting the robot stack to load the current tool file')

    def stack_exited(self):
        """Called by the app when the owned robot stack exits."""
        if self.relaunch:
            self.relaunch = False
            self.app.root.after(1500, lambda: self.app.guard(self.app.launch_stack))

    def check_live(self):
        checked = self.mtime()

        def finished(code):
            self.live_tip = tc.parse_tf_echo(self.app.processes.output('Check live TCP'))
            self.live_checked_mtime = checked
            self.reload()
            if self.live_tip is None:
                self.app.log('Tool', 'No tool0 -> probe_tcp transform received; is the robot stack running?',
                             tag='error')
            elif self.live_matches():
                self.app.log('Tool', 'Live TCP matches printing_tool.yaml', tag='ok')
            else:
                expected = tc.tip_in_tool0(self.config)
                self.app.log('Tool', 'Live TCP differs from the file: live '
                             f'{[round(v, 5) for v in self.live_tip]} m, file {[round(v, 5) for v in expected]} m. '
                             'Restart the robot stack.', tag='error')
        self.app.diagnostic_with_callback(
            'Check live TCP', ['ros2', 'run', 'tf2_ros', 'tf2_echo', 'tool0', 'probe_tcp', '-p', '6'], 6, finished)

    def confirm(self):
        if self.stack_outdated():
            raise ValueError('Restart the robot stack first: it was started before the last tool change')
        if not self.measured.get():
            raise ValueError('Measure the physical tip and tick the box first')
        if not self.live_matches():
            raise ValueError('Check the live TCP first; it must match the file')
        if not messagebox.askyesno('Confirm tool calibrated?', 'Mark printing_tool.yaml as calibrated: true? '
                                   'Physical capture, preflight and execution will accept this tool.',
                                   default='no'):
            return
        backup = tc.confirm(self.app.get('workspace'), self.live_tip)
        self.measured.set(False)
        self.app.log('Tool', f'Tool confirmed: calibrated: true (backup {backup})', tag='ok')
        self.reload()

    # ------------------------------------------------------------- pivoting
    def read_flange(self, then, retries=1):
        name = 'Read flange pose'

        def finished(code):
            samples = pivot.parse_samples(self.app.processes.output(name))
            if not pivot.steady(samples) and retries > 0:
                self.app.root.after(500, lambda: self.app.guard(lambda: self.read_flange(then, retries - 1)))
                return
            if not samples:
                self.app.log('Tool', 'No world -> tool0 transform received; is the robot stack running?',
                             tag='error')
                return
            if not pivot.steady(samples):
                self.app.log('Tool', 'Pose not captured: the tool moved while it was being read. Hold it still '
                             'and capture again.', tag='warn')
                return
            then(samples[-1])
        self.app.diagnostic_with_callback(name, ['ros2', 'run', 'tf2_ros', 'tf2_echo', 'world', 'tool0', '-p', '6'],
                                          4, finished)

    def capture_pivot(self):
        if self.app.processes.moving():
            raise ValueError('Capture poses with the robot standing still')

        def add(pose):
            if self.pivot_poses and min(
                    pivot.rotation_angle_deg(pivot.quat_matrix(q), pivot.quat_matrix(pose[1]))
                    for _, q in self.pivot_poses) < 2.0:
                self.app.log('Tool', 'Pose not added: re-orient the tool more (≥ 2°) from every captured pose',
                             tag='warn')
                return
            self.pivot_poses.append(pose)
            self.app.log('Tool', f'Pivot pose {len(self.pivot_poses)} captured', tag='ok')
            self.update_pivot()
        self.read_flange(add)

    def capture_vertical(self):
        def store(pose):
            self.vertical_q = pose[1]
            self.app.log('Tool', 'Needle-vertical pose captured', tag='ok')
            self.update_pivot()
        self.read_flange(store)

    def remove_pivot(self):
        if not self.pivot_poses:
            raise ValueError('No poses captured')
        self.pivot_poses.pop()
        self.update_pivot()

    def clear_pivot(self):
        self.pivot_poses.clear()
        self.vertical_q = None
        self.update_pivot()

    def update_pivot(self):
        self.pivot_result = self.pivot_proposal = None
        lines = [f'{len(self.pivot_poses)} pivot pose(s)' +
                 ('; needle-vertical pose captured' if self.vertical_q else '')]
        ok = False
        style = 'TLabel'
        if len(self.pivot_poses) >= 3 and self.config is not None:
            try:
                r = pivot.solve_pivot(self.pivot_poses)
                axis = pivot.needle_axis_tool0(self.vertical_q) if self.vertical_q else None
                prop = pivot.proposal(self.config, r, axis)
                self.pivot_result, self.pivot_proposal = r, prop
                ok, problems = pivot.quality(r)
                lines.append(f'Tip in tool0: {", ".join(f"{v * 1000:.2f}" for v in r["tip_tool0_m"])} mm  '
                             f'(flange-to-tip {prop["flange_to_tip_mm"]:.2f} mm, sideways {prop["sideways_mm"]:.2f} mm)')
                lines.append(f'Fixed point (world): {", ".join(f"{v:.4f}" for v in r["point_world_m"])} m')
                lines.append(f'Residual {r["rms_mm"]:.3f} mm RMS, worst {r["max_mm"]:.3f} mm; orientation spread '
                             f'{r["spread_deg"]:.0f}°')
                lines.append('Change from printing_tool.yaml: ' +
                             ', '.join(f'{a} {v:+.2f}' for a, v in zip('xyz', prop['shift_mm'])) +
                             f' mm (|{prop["shift_total_mm"]:.2f}| mm, tool0 axes)')
                if prop['axis_change_deg'] is not None:
                    lines.append(f'Measured needle direction differs from the file by {prop["axis_change_deg"]:.2f}°')
                lines.extend('• ' + p for p in problems)
                style = 'Ready.TLabel' if ok and r['rms_mm'] <= pivot.GOOD_RMS_MM else 'Warn.TLabel' if ok                     else 'Lock.TLabel'
            except ValueError as exc:
                lines.append(str(exc))
                style = 'Lock.TLabel'
        elif self.pivot_poses:
            lines.append('Capture more poses to compute the tip.')
        self.pivot_text.set('\n'.join(lines))
        self.pivot_label.configure(style=style)
        self.pivot_apply.configure(state='normal' if ok else 'disabled')

    def apply_pivot(self):
        if self.app.processes.moving():
            raise ValueError('Stop robot/pump motion before changing the tool')
        if self.pivot_result is None:
            raise ValueError('Capture pivot poses first')
        ok, problems = pivot.quality(self.pivot_result)
        if not ok:
            raise ValueError('\n'.join(problems))
        prop = self.pivot_proposal
        axis = self.use_axis.get()
        if axis and self.vertical_q is None:
            raise ValueError('Capture the needle-vertical pose first, or untick the needle-direction box')
        if not messagebox.askyesno(
                'Apply measured TCP?',
                f'Write the pivot-measured tip to printing_tool.yaml?\n\n'
                f'Moves the TCP by {prop["shift_total_mm"]:.2f} mm (residual {self.pivot_result["rms_mm"]:.3f} mm '
                f'RMS)' + (f' and turns the needle axis by {prop["axis_change_deg"]:.2f}°' if axis else '') +
                '.\n\nThis sets calibrated: false. Then restart the robot stack, check the live TCP and '
                'confirm on this tab.', default='no'):
            return
        self.last_backup = pivot.apply_measured(self.app.get('workspace'), prop, axis)
        self.live_tip = None
        self.measured.set(False)
        self.app.invalidate()
        self.app.log('Tool', f'Measured TCP applied (pivot, {self.pivot_result["poses"]} poses, '
                     f'{self.pivot_result["rms_mm"]:.3f} mm RMS); calibrated: false. Backup: {self.last_backup}',
                     tag='warn')
        self.reload()
        self.update_pivot()

    def tick(self):
        """Called once a second by the app clock."""
        try:
            mtime = self.mtime()
            if mtime != getattr(self, '_seen_mtime', None):
                self._seen_mtime = mtime
                self.reload()
            else:
                self.refresh()
        except tk.TclError:
            pass

    @staticmethod
    def now():
        return time.time()
