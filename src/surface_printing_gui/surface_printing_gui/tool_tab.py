"""Tool tab: change the needle/TCP and confirm the measured tool, inside the GUI.

Flow: preview a needle (preset, extension or flange-to-tip distance) -> apply
(writes printing_tool.yaml with calibrated: false and a backup) -> restart the
robot stack so it loads the new TCP -> check the live tool0 -> probe_tcp TF
against the file -> tick the measured-tip box -> confirm (calibrated: true).
"""
import time
import tkinter as tk
from tkinter import messagebox, ttk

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
