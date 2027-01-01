"""Tk desktop workflow console. The existing ROS executors remain authoritative."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import shlex
import shutil
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import traceback

from .commands import (Session, PlanGate, PLAN_MAX_AGE_SEC, MAX_DURATION_SEC,
                       action_outcome, auto_duration, budget_problems, bounded, convert, csv_lines, dispense, execution,
                       cycle_pump, cycle_settings, timed_steps,
                       failure_reason, integer, number, path, plan, read_plan_info,
                       ros_run, stop_commands)
from .processes import ProcessManager
from .instruments import Instruments
from . import theme

PAGES = ('1  Session', '2  Geometry', '3  Path', '4  Plan & Print', '5  Syringe', '6  Diagnostics', '7  Tool',
         '8  Calibration')
# Keep the plan expiry margin so the executor's own 300 s age test cannot race us.
EXPIRY_MARGIN_SEC = 15
LOG_LIMIT = 3000


class PrintingApp(Instruments):
    def __init__(self, root, workspace=None, pipeline=None):
        self.root = root
        self.root.title('UR5e | Surface Printing Console')
        width, height = theme.fit_window(root, 1240, 940)
        self.root.geometry(f'{width}x{height}')
        self.root.minsize(min(980, width), min(680, height))
        self.processes = ProcessManager()
        self.mock_window = None
        self.gate = PlanGate()
        self.callbacks = {}
        self.task = None
        self.variables = {}
        self.entries = {}
        self.field_rows = {}
        self.sequence = 0
        self.last_mode = 'mock'
        self.closing = False
        self.plan_info = None
        self.plan_info_key = None
        self.last_failure = ''
        self.log_lines = []
        self.confirmed = tk.BooleanVar(value=False)
        self.extrude = tk.BooleanVar(value=False)
        self.pump_confirmed = tk.BooleanVar(value=False)
        self.mock_isolated = tk.BooleanVar(value=False)
        self.errors_only = tk.BooleanVar(value=False)
        self.autoscroll = tk.BooleanVar(value=True)
        self.palette = theme.apply(root)
        self.build_header()
        self.build_toolbar()
        self.instrument_bar()
        panes = ttk.PanedWindow(root, orient='vertical')
        panes.pack(fill='both', expand=True, padx=12, pady=(0, 4))
        self.notebook = ttk.Notebook(panes)
        panes.add(self.notebook, weight=4)
        self.pages = {name: self.page(name) for name in PAGES}
        self.setup_page(workspace or str(Path.home() / 'ur5e_ws'),
                        pipeline or str(Path.home() / 'Surface_printing_path_generation_pipeline'))
        self.geometry_page()
        self.path_page()
        self.print_page()
        self.pump_page()
        self.diagnostics_page()
        from .tool_tab import ToolTab
        self.tool = ToolTab(self, self.pages['7  Tool'])
        from .calibration_tab import CalibrationTab
        self.calibration = CalibrationTab(self, self.pages['8  Calibration'])
        panes.add(self.build_log_panel(panes), weight=1)
        self.root.after(100, lambda: self._initial_sash(panes))
        self.plan_state = tk.StringVar(value='No checked plan | execute is locked')
        footer = ttk.Frame(root, style='Footer.TFrame', padding=(14, 4))
        footer.pack(fill='x')
        self.plan_label = ttk.Label(footer, textvariable=self.plan_state, style='Footer.TLabel')
        self.plan_label.pack(side='left')
        self.failure = tk.StringVar(value='')
        ttk.Label(footer, textvariable=self.failure, style='FooterError.TLabel').pack(side='right')
        for key in self.job_fields:
            self.variables[key].trace_add('write', self.invalidate)
        self.variables['mode'].trace_add('write', self.mode_changed)
        self.variables['print_pattern'].trace_add('write', self.rate_changed)
        self.variables['duration_auto'].trace_add('write', self.rate_changed)
        self.rate_changed()
        theme.enable_wheel_scrolling(root)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.poll_after = self.root.after(100, self.poll)
        self.clock_after = self.root.after(500, self.clock)
        self.log('GUI', 'Source ROS Jazzy and the built workspace before launching. Mock mode is the default.')
        if not shutil.which('ros2'):
            self.log('GUI', 'ros2 is not on PATH. Geometry can still run; source ROS before using robot tools.')
        self.update_indicators()

    # ------------------------------------------------------------------ layout
    def build_header(self):
        p = self.palette
        header = tk.Frame(self.root, bg=p['header'], padx=20, pady=10)
        header.pack(fill='x')
        tk.Label(header, text='UR5e  /  SURFACE PRINTING', bg=p['header'], fg='white',
                 font=theme.font(17, 'bold')).pack(side='left')
        self.mode_badge = tk.Label(header, text='MOCK', font=theme.font(10, 'bold'), padx=10, pady=3)
        self.mode_badge.pack(side='left', padx=(16, 6))
        self.domain_badge = tk.Label(header, text='DOMAIN 78', bg=p['header_chip'], fg='white',
                                     font=theme.font(10, 'bold'), padx=10, pady=3)
        self.domain_badge.pack(side='left', padx=6)
        self.ros_badge = tk.Label(header, text='', font=theme.font(9, 'bold'), padx=8, pady=3)
        self.ros_badge.pack(side='left', padx=6)
        self.tool_badge = tk.Label(header, text='', font=theme.font(9, 'bold'), padx=8, pady=3, cursor='hand2')
        self.tool_badge.pack(side='left', padx=6)
        self.tool_badge.bind('<Button-1>', lambda event: self.notebook.select(PAGES.index('7  Tool')))
        self.status = tk.StringVar(value='MOCK MODE | No workflow running')
        tk.Label(header, textvariable=self.status, bg=p['header'], fg=p['header_text'],
                 font=theme.font(10)).pack(side='right')

    def build_toolbar(self):
        bar = ttk.Frame(self.root, padding=(14, 8))
        bar.pack(fill='x')
        steps = ttk.Frame(bar)
        steps.pack(side='left')
        self.step_labels = {}
        for index, (key, text) in enumerate((('path', 'Path'), ('plan', 'Plan'), ('check', 'Check'),
                                             ('review', 'Reviewed'), ('execute', 'Execute'))):
            if index:
                ttk.Label(steps, text='›', style='Step.TLabel').pack(side='left', padx=2)
            label = ttk.Label(steps, text=text, style='StepTodo.TLabel', padding=(9, 3))
            label.pack(side='left')
            self.step_labels[key] = label
        self.expiry = tk.StringVar(value='')
        ttk.Label(bar, textvariable=self.expiry, style='Note.TLabel').pack(side='left', padx=14)
        ttk.Button(bar, text='REQUEST ROBOT + PUMP STOP', style='Danger.TButton',
                   command=self.request_stop).pack(side='right')
        ttk.Button(bar, text='Open mock verification',
                   command=lambda: self.guard(self.open_mock_window)).pack(side='right', padx=8)

    def _initial_sash(self, panes, attempt=0):
        """Give the tabs most of the height; the divider stays user-adjustable."""
        try:
            height = panes.winfo_height()
            if height > 300:
                panes.sashpos(0, max(200, height - 170))
            elif attempt < 20:
                self.root.after(100, lambda: self._initial_sash(panes, attempt + 1))
        except tk.TclError:
            pass

    def build_log_panel(self, parent):
        box = ttk.Frame(parent, padding=(0, 6, 0, 0))
        head = ttk.Frame(box)
        head.pack(fill='x')
        ttk.Label(head, text='Live output', style='Subheading.TLabel').pack(side='left')
        ttk.Label(head, text='commands run in the selected ROS domain | drag the divider to resize',
                  style='Note.TLabel').pack(side='left', padx=10)
        ttk.Button(head, text='Save…', style='Small.TButton', command=self.save_log).pack(side='right')
        ttk.Button(head, text='Clear', style='Small.TButton', command=self.clear_log).pack(side='right', padx=4)
        ttk.Checkbutton(head, text='Auto-scroll', variable=self.autoscroll).pack(side='right', padx=6)
        ttk.Checkbutton(head, text='Errors/warnings only', variable=self.errors_only,
                        command=self.render_log).pack(side='right', padx=6)
        body = ttk.Frame(box)
        body.pack(fill='both', expand=True, pady=(4, 0))
        p = self.palette
        self.logs = tk.Text(body, height=6, bg=p['log_bg'], fg=p['log_fg'], relief='flat',
                            insertbackground='white', font=theme.mono(9), wrap='word',
                            padx=8, pady=6, borderwidth=0)
        scroll = ttk.Scrollbar(body, orient='vertical', command=self.logs.yview)
        self.logs.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.logs.pack(side='left', fill='both', expand=True)
        for tag, colour in (('error', p['log_error']), ('warn', p['log_warn']), ('gui', p['log_gui']),
                            ('cmd', p['log_cmd']), ('ok', p['log_ok'])):
            self.logs.tag_configure(tag, foreground=colour)
        self.logs.tag_configure('cmd', font=theme.mono(9, 'bold'))
        self.logs.configure(state='disabled')
        return box

    def page(self, name):
        container = ttk.Frame(self.notebook)
        self.notebook.add(container, text=name)
        canvas = tk.Canvas(container, highlightthickness=0, bg=self.palette['bg'], borderwidth=0)
        scrollbar = ttk.Scrollbar(container, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        frame = ttk.Frame(canvas, padding=(18, 8, 18, 18))
        window = canvas.create_window((0, 0), window=frame, anchor='nw')
        frame.bind('<Configure>', lambda event: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda event: canvas.itemconfigure(window, width=event.width))
        theme.mark_scrollable(canvas)
        frame.columnconfigure(0, weight=1)
        return frame

    def card(self, parent, title, note='', column=None, row=None, columnspan=1, padx=(0, 0)):
        """A titled group. Returns the inner frame whose column 1 stretches."""
        if row is None:
            row = parent.grid_size()[1]
        frame = ttk.LabelFrame(parent, text=title, padding=(14, 8, 14, 12), style='Card.TLabelframe')
        frame.grid(row=row, column=column or 0, columnspan=columnspan, sticky='nsew',
                   pady=(10, 0), padx=padx)
        frame.columnconfigure(1, weight=1)
        if note:
            ttk.Label(frame, text=note, style='Note.TLabel', wraplength=520 if column is not None else 1000,
                      justify='left').grid(row=0, column=0, columnspan=3, sticky='w', pady=(0, 8))
        return frame

    def columns(self, parent):
        frame = ttk.Frame(parent)
        frame.grid(row=parent.grid_size()[1], column=0, sticky='nsew')
        frame.columnconfigure(0, weight=1, uniform='col')
        frame.columnconfigure(1, weight=1, uniform='col')
        return frame

    def section(self, parent, text, note=''):
        row = parent.grid_size()[1]
        ttk.Label(parent, text=text, style='Heading.TLabel').grid(row=row, column=0, columnspan=3, sticky='w', pady=(14, 5))
        if note:
            ttk.Label(parent, text=note, style='Note.TLabel', wraplength=1000).grid(
                row=row+1, column=0, columnspan=3, sticky='w', pady=(0, 8))

    def field(self, parent, key, label, default='', choices=None, browse=None, numeric=None, width=None,
              stretch=True, editable=False):
        var = self.variables.setdefault(key, tk.StringVar(value=default))
        row = parent.grid_size()[1]
        text = ttk.Label(parent, text=label)
        text.grid(row=row, column=0, sticky='w', padx=(0, 15), pady=3)
        widget = (ttk.Combobox(parent, textvariable=var, values=choices, width=width or 18,
                               state='normal' if editable else 'readonly')
                  if choices else ttk.Entry(parent, textvariable=var, width=width or 18))
        widget.grid(row=row, column=1, sticky='ew' if stretch else 'w', pady=3)
        widgets = [text, widget]
        if browse:
            button = ttk.Button(parent, text='Browse…', style='Small.TButton',
                                command=lambda: self.browse(var, browse))
            button.grid(row=row, column=2, padx=(6, 0))
            widgets.append(button)
        if numeric is not None and not choices:
            theme.live_validate(widget, var, numeric)
        self.entries[key] = widget
        self.field_rows[key] = widgets
        return var

    def buttons(self, parent, specs, primary=()):
        frame = ttk.Frame(parent)
        frame.grid(row=parent.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(10, 2))
        created = []
        for label, callback in specs:
            button = ttk.Button(frame, text=label, command=lambda fn=callback: self.guard(fn),
                                style='Primary.TButton' if label in primary else 'TButton')
            button.pack(side='left', padx=(0, 8))
            created.append(button)
        return created

    def checkbox(self, parent, label, var):
        widget = ttk.Checkbutton(parent, text=label, variable=var)
        widget.grid(row=parent.grid_size()[1], column=0, columnspan=3, sticky='w', pady=4)
        return widget

    def browse(self, var, kind):
        current = Path(var.get()).expanduser() if var.get().strip() else Path.home()
        initial = str(current if kind == 'dir' and current.is_dir() else current.parent)
        result = (filedialog.askdirectory(initialdir=initial) if kind == 'dir' else
                  filedialog.asksaveasfilename(initialdir=initial, initialfile=current.name) if kind == 'save' else
                  filedialog.askopenfilename(initialdir=initial))
        if result:
            var.set(result)

    def get(self, key):
        return self.variables[key].get()

    def guard(self, action):
        try:
            action()
        except (ValueError, OSError, RuntimeError) as exc:
            messagebox.showerror('Cannot run this step', str(exc))

    def session(self):
        return Session(self.get('mode'), integer(self.get('domain'), 'ROS domain', 0, 232),
                       str(Path(self.get('workspace')).expanduser().resolve()))

    def open_mock_window(self):
        if self.mock_window is not None:
            self.mock_window.window.deiconify()
            self.mock_window.window.lift()
            return
        s = self.session()
        if s.mode != 'mock' or s.domain != 78:
            raise ValueError('Select mock mode and ROS domain 78 before opening mock verification.')
        from .mock_window import MockWindow
        self.mock_window = MockWindow(self)

    def mode_changed(self, *args):
        mode = self.get('mode')
        if mode != self.last_mode:
            self.variables['domain'].set('78' if mode == 'mock' else '77')
            self.last_mode = mode
            self.confirmed.set(False)
            self.extrude.set(False)
            self.pump_confirmed.set(False)
        self.invalidate()
        self.update_indicators()

    def invalidate(self, *args):
        self.gate.invalidate()
        self.update_execute_button()
        if hasattr(self, 'budget_fix'):
            self.budget_hint.set('')
            self.budget_suggestion = {}
            self.budget_fix.grid_remove()
        if hasattr(self, 'plan_state'):
            self.plan_state.set('Job changed | plan and check again before execution')

    def plan_expired(self):
        info = self.current_plan_info()
        return bool(info and info['age'] is not None and info['age'] > PLAN_MAX_AGE_SEC - EXPIRY_MARGIN_SEC)

    def update_execute_button(self, *args):
        if hasattr(self, 'execute_button'):
            allowed = (self.gate.checked is not None and self.confirmed.get() and self.task is None
                       and not (self.get('mode') == 'mock' and self.extrude.get())
                       and not self.plan_expired() and not self.tool_blocks_physical())
            self.execute_button.configure(state='normal' if allowed else 'disabled')
        if hasattr(self, 'step_labels'):
            self.update_steps()

    # ------------------------------------------------------------------ pages
    def setup_page(self, workspace, pipeline):
        p = self.pages['1  Session']
        top = self.card(p, 'Session', 'Run this console from a terminal that has sourced ROS Jazzy and this '
                        'workspace. Child processes inherit that environment.')
        self.field(top, 'mode', 'Operating mode', 'mock', choices=('mock', 'physical'), stretch=False)
        self.field(top, 'domain', 'ROS domain', '78', numeric=(0, 232, True), stretch=False)
        self.field(top, 'workspace', 'ROS workspace root', workspace, browse='dir')
        self.field(top, 'pipeline', 'Offline geometry repository', pipeline, browse='dir')
        cols = self.columns(p)
        launch = self.card(cols, 'Launch', column=0, padx=(0, 8))
        self.checkbox(launch, 'For mock work: physical drivers are stopped\nand pump power is disconnected',
                      self.mock_isolated)
        frame = ttk.Frame(launch)
        frame.grid(row=launch.grid_size()[1], column=0, columnspan=3, sticky='ew', pady=(8, 0))
        for label, fn, style in (('Launch robot + MoveIt + RViz', self.launch_stack, 'Primary.TButton'),
                                 ('Launch syringe controller', self.launch_syringe, 'TButton'),
                                 ('Physical preflight', self.preflight, 'TButton')):
            ttk.Button(frame, text=label, style=style, command=lambda fn=fn: self.guard(fn)).pack(fill='x', pady=3)
        right = self.card(cols, 'Physical robot and pump', 'Used only in physical mode.', column=1, row=0, padx=(8, 0))
        self.field(right, 'robot_ip', 'UR5e IP', '192.168.1.102')
        self.field(right, 'reverse_ip', 'ROS computer IP', '192.168.1.100')
        self.field(right, 'calibration', 'Kinematics YAML', str(Path.home() / 'ur5e_calibration.yaml'), browse='file')
        self.field(right, 'pump_config', 'Syringe YAML (blank = default)', '', browse='file')
        owned = self.card(p, 'Owned processes', 'Interrupt sends SIGINT so launches clean up. If a process does '
                          'not exit, Force stop escalates to SIGTERM, then SIGKILL. Motion clients are stopped with '
                          'REQUEST STOP instead.')
        self.job_tree = ttk.Treeview(owned, columns=('kind', 'session', 'time', 'state'), show='tree headings',
                                     height=5, selectmode='browse')
        for column, heading, width in (('#0', 'Process', 220), ('kind', 'Type', 110), ('session', 'Session', 150),
                                       ('time', 'Running', 90), ('state', 'State', 200)):
            self.job_tree.heading(column, text=heading, anchor='w')
            self.job_tree.column(column, width=width, anchor='w', stretch=column in ('#0', 'state'))
        self.job_tree.grid(row=owned.grid_size()[1], column=0, columnspan=3, sticky='ew')
        self.job_buttons = self.buttons(owned, [('Interrupt selected', self.interrupt_selected),
                                                ('Force stop selected', self.force_selected),
                                                ('Shut down all background', self.shutdown_background)])

    def launch_stack(self):
        s = self.session()
        if s.simulation:
            if not self.mock_isolated.get():
                raise ValueError('Confirm physical drivers are stopped and pump power is disconnected')
            argv = ['ros2', 'launch', 'ur5e_probe_moveit_config', 'demo.launch.py']
        else:
            argv = ['ros2', 'launch', 'ur5e_probe_moveit_config', 'real_robot.launch.py',
                    'robot_ip:='+self.get('robot_ip'), 'reverse_ip:='+self.get('reverse_ip'),
                    'kinematics_params_file:='+path(self.get('calibration'), 'Robot calibration', True)]
        if 'Robot stack' in self.processes.jobs:
            raise ValueError('This console already owns a running robot stack (see Owned processes).')

        def checked(code):
            text = '\n'.join(self.processes.output('Check for running stack'))
            if code == 0 and '/move_group' in text:
                if not messagebox.askyesno(
                        'MoveIt is already running',
                        f'A move_group node is already running on ROS domain {s.domain} '
                        '(not started by this console). A second stack will conflict with it.\n\n'
                        'Launch another stack anyway?', default='no'):
                    self.log('GUI', 'Launch cancelled: an external MoveIt stack is already running on this domain.')
                    return
            self.guard(lambda: self.run('Robot stack', argv, background=True, session=s))
        if shutil.which('ros2') and shutil.which('timeout'):
            self.run('Check for running stack', bounded(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'], 10),
                     callback=checked)
        else:
            self.run('Robot stack', argv, background=True)

    def preflight(self):
        self.require_tool()
        self.run('Preflight', ros_run('surface_printing', 'hardware_preflight'))

    def launch_syringe(self):
        if self.session().simulation:
            raise ValueError('Serial pump launch is disabled in mock mode')
        argv = ['ros2', 'launch', 'syringe_controller', 'syringe.launch.py']
        if self.get('pump_config').strip():
            argv.append('config:='+path(self.get('pump_config'), 'Syringe config', True))
        self.run('Syringe controller', argv, background=True)

    def geometry_page(self):
        p = self.pages['2  Geometry']
        mesh = self.card(p, 'Process a mesh offline', 'Use millimetre geometry for the raster export. Each step writes '
                         'the output file; “Use output as next input” chains steps and proposes a new output name. '
                         'No robot motion is requested.')
        self.field(mesh, 'mesh_input', 'Input mesh', '', browse='file')
        self.field(mesh, 'mesh_output', 'Output mesh', '/tmp/printing_mesh.ply', browse='save')
        self.field(mesh, 'normalization', 'Normalization JSON', '/tmp/printing_normalization.json', browse='save')
        self.field(mesh, 'source_up', 'Original up axis', 'z', choices=('x', '-x', 'y', '-y', 'z', '-z'))
        self.buttons(mesh, [('Inspect', lambda: self.geometry('inspect')),
                            ('Prepare', lambda: self.geometry('prepare')),
                            ('Keep largest component', lambda: self.geometry('filter')),
                            ('Normalize', lambda: self.geometry('normalize')),
                            ('Use output as next input', self.next_mesh_input)])
        cols = self.columns(p)
        raster = self.card(cols, 'Raster patch', 'Projection, U and V axes must be distinct. Limits and spacing use '
                           'mesh units. The CSV is in the object frame.', column=0, padx=(0, 8))
        self.field(raster, 'projection', 'Projection axis', 'z', choices=('x', 'y', 'z'))
        self.field(raster, 'side', 'Projection side', 'positive', choices=('positive', 'negative'))
        self.field(raster, 'u_axis', 'U axis', 'x', choices=('x', 'y', 'z'))
        self.field(raster, 'v_axis', 'V axis', 'y', choices=('x', 'y', 'z'))
        for key, label, default in [('u_min', 'U minimum', '-20'), ('u_max', 'U maximum', '20'),
                                    ('v_min', 'V minimum', '-20'), ('v_max', 'V maximum', '20')]:
            self.field(raster, key, label, default, numeric=(None, None))
        spacing = self.card(cols, 'Spacing, output and scaling', column=1, row=0, padx=(8, 0))
        for key, label, default, bounds in [('angle', 'Raster angle (degrees)', '0', (None, None)),
                                            ('point_spacing', 'Point spacing (mm)', '1', (0.001, None)),
                                            ('line_spacing', 'Line spacing (mm)', '5', (0.001, None)),
                                            ('standoff', 'Standoff (mm)', '2', (0, None))]:
            self.field(spacing, key, label, default, numeric=bounds)
        self.field(spacing, 'object_csv', 'Object-mm raster CSV', '/tmp/object_raster.csv', browse='save')
        self.field(spacing, 'scale', 'Uniform scale factor', '1.5', numeric=(0.001, None))
        self.field(spacing, 'scaled_csv', 'Scaled CSV', '/tmp/object_raster_scaled.csv', browse='save')
        actions = self.card(p, 'Generate')
        self.buttons(actions, [('Generate raster', lambda: self.geometry('raster')),
                               ('Validate raster', lambda: self.geometry('validate')),
                               ('Scale mesh + raster', lambda: self.geometry('scale')),
                               ('Generate test saddle', lambda: self.geometry('saddle'))])

    def next_mesh_input(self):
        output = self.get('mesh_output').strip()
        if not output:
            raise ValueError('Choose an output mesh first')
        self.variables['mesh_input'].set(output)
        source = Path(output)
        stem = re.sub(r'_(next|step)\d*$', '', source.stem)
        suffix = '.ply' if source.suffix.lower() in ('.stl', '') else source.suffix
        index = 1
        candidate = source.with_name(f'{stem}_next{suffix}')
        while candidate.exists() or str(candidate) == output:
            index += 1
            candidate = source.with_name(f'{stem}_next{index}{suffix}')
        self.variables['mesh_output'].set(str(candidate))
        self.log('GUI', f'Next input: {output} | proposed output: {candidate}')

    def geometry(self, operation):
        repo = Path(self.get('pipeline')).expanduser().resolve()
        if not (repo/'pyproject.toml').is_file():
            raise ValueError('Select the offline geometry repository on the Session tab')
        scripts = {'inspect': 'inspect_mesh.py', 'prepare': 'prepare_mesh.py', 'filter': 'filter_mesh_components.py',
                   'normalize': 'normalize_mesh_frame.py', 'raster': 'generate_projected_raster.py',
                   'validate': 'validate_toolpath.py', 'scale': 'scale_surface_job.py', 'saddle': 'generate_saddle_stl.py'}
        script = repo/scripts[operation]
        if not script.is_file():
            raise ValueError(f'Missing geometry script: {script}')
        argv = ['uv', 'run', '--project', str(repo), 'python', str(script)]
        if operation == 'saddle':
            argv += ['--output', path(self.get('mesh_output'), 'Output mesh')]
            if Path(self.get('mesh_output')).suffix.lower() != '.stl':
                raise ValueError('Test saddle output must have .stl extension')
        elif operation == 'validate':
            argv += ['--input', path(self.get('object_csv'), 'Object CSV', True),
                     '--expected-standoff', str(number(self.get('standoff'), 'Standoff', 0)),
                     '--max-point-step', str(2*number(self.get('point_spacing'), 'Spacing', 0.001))]
        else:
            source = path(self.get('mesh_input'), 'Input mesh', True)
            if operation == 'inspect':
                argv += ['--mesh', source, '--skip-topology']
            elif operation in ('prepare', 'filter', 'normalize'):
                output = path(self.get('mesh_output'), 'Output mesh')
                if output == source:
                    raise ValueError('Use a separate output mesh (or click “Use output as next input”)')
                if Path(output).exists() and not messagebox.askyesno('Replace output?', f'Replace {output}?'):
                    return
                argv += ['--input', source, '--output', output]
                if operation == 'prepare':
                    argv += ['--orient-triangles', '--overwrite']
                if operation == 'filter':
                    argv += ['--keep-largest', '1']
                if operation == 'normalize':
                    argv += ['--source-up='+self.get('source_up'), '--units', 'mm',
                             '--transform-output', path(self.get('normalization'), 'Transform JSON')]
            elif operation == 'raster':
                axes = [self.get(k) for k in ('projection', 'u_axis', 'v_axis')]
                if len(set(axes)) != 3:
                    raise ValueError('Projection, U and V axes must be distinct')
                if (number(self.get('u_min'), 'U min') >= number(self.get('u_max'), 'U max') or
                        number(self.get('v_min'), 'V min') >= number(self.get('v_max'), 'V max')):
                    raise ValueError('Patch minimum must be less than maximum')
                argv += ['--mesh', source, '--output-csv', path(self.get('object_csv'), 'Object CSV'),
                         '--projection-axis', axes[0], '--projection-side', self.get('side'),
                         '--u-axis', axes[1], '--v-axis', axes[2]]
                for key, flag, low in [('u_min', '--u-min', None), ('u_max', '--u-max', None),
                                       ('v_min', '--v-min', None), ('v_max', '--v-max', None),
                                       ('angle', '--raster-angle-deg', None), ('point_spacing', '--point-spacing', 0.001),
                                       ('line_spacing', '--line-spacing', 0.001), ('standoff', '--standoff', 0)]:
                    argv += [flag, str(number(self.get(key), key.replace('_', ' ').capitalize(), low))]
            elif operation == 'scale':
                output = path(self.get('mesh_output'), 'Output mesh')
                raw = path(self.get('object_csv'), 'Object CSV', True)
                scaled = path(self.get('scaled_csv'), 'Scaled CSV')
                if source == output or raw == scaled:
                    raise ValueError('Scale outputs must differ from inputs')
                argv += ['--input-mesh', source, '--input-toolpath', raw, '--output-mesh', output,
                         '--output-toolpath', scaled, '--scale-factor', str(number(self.get('scale'), 'Scale', 0.001)),
                         '--center-mode', 'origin', '--standoff-mm', str(number(self.get('standoff'), 'Standoff', 0))]
        self.run('Geometry '+operation, argv)

    def path_page(self):
        p = self.pages['3  Path']
        cols = self.columns(p)
        left = self.card(cols, 'Path designer', 'Choose a shape, set any dimensions and orient it; the preview '
                         'updates as you type. “Generate” captures the live nozzle tip and writes the path there. '
                         'It never moves the robot.', column=0, padx=(0, 8))
        right = self.card(cols, 'Preview (relative to the nozzle tip, world axes)', column=1, row=0, padx=(8, 0))
        from .designer import PathDesigner
        self.designer = PathDesigner(self, left, right)
        self.field(right, 'world_csv', 'World-meter path CSV', '/tmp/demo_path.csv', browse='save')
        self.capture_buttons = self.buttons(right, [('Generate path at current nozzle pose', self.capture_path)],
                                            primary=('Generate path at current nozzle pose',))
        reg = self.card(p, 'Register an offline object path', 'Input is the object-mm CSV from Geometry. Enter '
                        'a measured normalized-object-to-world pose. Conversion is applied once and does not '
                        'locate the object.')
        self.variables.setdefault('register_source', tk.StringVar(value='raster'))
        self.field(reg, 'register_source', 'Object CSV to register', 'raster', choices=('raster', 'scaled'),
                   stretch=False)
        grid = ttk.Frame(reg)
        grid.grid(row=reg.grid_size()[1], column=0, columnspan=3, sticky='ew')
        for index, (key, label, default) in enumerate(
                [('object_x', 'X (m)', '0.55'), ('object_y', 'Y (m)', '-0.25'), ('object_z', 'Z (m)', '0.10'),
                 ('object_roll', 'Roll (°)', '0'), ('object_pitch', 'Pitch (°)', '0'), ('object_yaw', 'Yaw (°)', '0')]):
            var = self.variables.setdefault(key, tk.StringVar(value=default))
            ttk.Label(grid, text=label).grid(row=0, column=2 * index, sticky='w', padx=(0 if index == 0 else 12, 4))
            entry = ttk.Entry(grid, textvariable=var, width=8)
            entry.grid(row=0, column=2 * index + 1, sticky='w')
            theme.live_validate(entry, var, (None, None))
        self.buttons(reg, [('Convert object CSV → world CSV', self.convert_path)])

    def tool_blocks_physical(self):
        """Physical work needs the tool confirmed on the Tool tab (calibrated: true)."""
        tool = getattr(self, 'tool', None)
        return bool(tool and self.get('mode') == 'physical' and not tool.calibrated())

    def require_tool(self):
        if self.tool_blocks_physical():
            raise ValueError('The tool is not confirmed (printing_tool.yaml has calibrated: false). '
                             'Finish the steps on the Tool tab before physical capture, preflight or execution.')

    def capture_path(self):
        self.require_tool()
        self.designer.generate()

    def convert_path(self):
        source = self.get('scaled_csv') if self.get('register_source') == 'scaled' else self.get('object_csv')
        argv = convert(source, self.get('world_csv'),
                       [self.get(k) for k in ('object_x', 'object_y', 'object_z')],
                       [self.get(k) for k in ('object_roll', 'object_pitch', 'object_yaw')])
        self.invalidate()
        self.run('Register CSV', argv)

    def print_page(self):
        p = self.pages['4  Plan & Print']
        cols = self.columns(p)
        left = self.card(cols, '1 · Plan and check', 'Uses the world-meter CSV from Path. Position the nozzle at '
                         'its start, add collisions in RViz, then plan. No approach, retract or return is added.',
                         column=0, padx=(0, 8))
        self.field(left, 'line', 'Line ID', '0', choices=('0',), editable=True)
        self.line_note = tk.StringVar(value='')
        ttk.Label(left, textvariable=self.line_note, style='Note.TLabel').grid(
            row=left.grid_size()[1], column=1, columnspan=2, sticky='w')
        self.line_key = None
        for key, label, default, bounds in [('speed', 'Max TCP speed (mm/s)', '1', (0.1, 10)),
                                            ('avg_speed', 'Target TCP speed (mm/s; blank = max)', '', (0.1, 10, False, True)),
                                            ('velocity', 'Velocity scaling', '0.01', (0.0001, 1)),
                                            ('acceleration', 'Acceleration scaling', '0.01', (0.0001, 1)),
                                            ('eef_step', 'EEF step (m)', '0.001', (0.00001, 0.01))]:
            self.field(left, key, label, default, numeric=bounds)
        self.speed_tolerance_row(left)
        self.field(left, 'trajectory', 'Saved plan YAML', '/tmp/surface_line_plan.yaml', browse='save')
        self.plan_buttons = self.buttons(left, [('1. Plan + publish RViz preview', self.plan_path),
                                                ('2. Check saved plan (no motion)', self.check_plan)])
        self.plan_summary = tk.StringVar(value='No plan yet.')
        ttk.Label(left, textvariable=self.plan_summary, style='Info.TLabel', wraplength=520,
                  justify='left').grid(row=left.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(8, 0))
        self.budget_hint = tk.StringVar(value='')
        hint = ttk.Label(left, textvariable=self.budget_hint, style='Warn.TLabel', wraplength=520, justify='left')
        hint.grid(row=left.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(6, 0))
        self.budget_fix = ttk.Button(left, text='Apply suggested budgets and re-plan', style='Small.TButton',
                                     command=lambda: self.guard(self.apply_budget_fix))
        self.budget_fix.grid(row=left.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(4, 0))
        self.budget_fix.grid_remove()
        self.budget_suggestion = {}
        right = self.card(cols, '2 · Rehearse or print', 'Execution repeats model/start/scene/speed checks. '
                          f'Plans expire {PLAN_MAX_AGE_SEC // 60} minutes after planning. A run consumes the plan.',
                          column=1, row=0, padx=(8, 0))
        self.field(right, 'print_pattern', 'Extrusion mode', 'Continuous',
                   choices=('Continuous', 'Push / retract cycles'))
        self.field(right, 'print_a', 'Push A (steps)', '10', numeric=(1, 500000, True))
        self.field(right, 'print_b', 'Retract B (steps)', '5', numeric=(1, 500000, True))
        self.field(right, 'step_rate_hz', 'Pulse frequency (Hz)', '200', numeric=(1, 5000, True))
        self.cycle_note = ttk.Label(right, style='Note.TLabel', wraplength=470,
                                    text='V5+ • Repeats during motion. Stops mid-cycle if needed. '
                                         'Use A > B for net extrusion.')
        self.cycle_note.grid(row=right.grid_size()[1], column=0, columnspan=3, sticky='w')
        self.field(right, 'max_pulses', 'Pulse budget (0 = no count cap)', '0', numeric=(0, 2147483647, True))
        self.variables.setdefault('duration_auto', tk.StringVar(value='1'))
        auto = ttk.Checkbutton(right, text='Size the duration budget from the plan (plan + 8 s)',
                               variable=self.variables['duration_auto'], onvalue='1', offvalue='0')
        auto.grid(row=right.grid_size()[1], column=0, columnspan=3, sticky='w', pady=(2, 0))
        self.field(right, 'duration', f'Duration budget (s, ≤{MAX_DURATION_SEC})', '100',
                   numeric=(0.01, MAX_DURATION_SEC))
        self.field(right, 'start_tolerance', 'Start tolerance (rad)', '0.01', numeric=(0.001, 0.03))
        self.checkbox(right, 'I reviewed the full RViz path, calibration, scene,\ncontroller and physical stop setup',
                      self.confirmed)
        self.checkbox(right, 'Enable physical extrusion during robot motion', self.extrude)
        ttk.Label(right, textvariable=self.pump_readiness, wraplength=450, justify='left').grid(
            row=right.grid_size()[1], column=0, columnspan=3, sticky='w', pady=4)
        self.execute_button = self.buttons(right, [('3. Execute checked plan', self.execute_plan)],
                                           primary=('3. Execute checked plan',))[0]
        self.execute_button.configure(state='disabled')
        self.confirmed.trace_add('write', self.update_execute_button)
        self.extrude.trace_add('write', self.update_execute_button)
        self.job_fields = ('mode', 'domain', 'workspace', 'world_csv', 'trajectory', 'line', 'speed', 'avg_speed',
                           'speed_tol', 'velocity', 'acceleration', 'eef_step', 'duration', 'duration_auto',
                           'step_rate_hz', 'max_pulses', 'start_tolerance',
                           'print_pattern', 'print_a', 'print_b')

    def speed_tolerance_row(self, parent):
        """Slider + entry for the reported target-speed band (±%)."""
        var = self.variables.setdefault('speed_tol', tk.StringVar(value='5'))
        row = parent.grid_size()[1]
        ttk.Label(parent, text='Target-speed tolerance (±%)').grid(row=row, column=0, sticky='w', padx=(0, 15), pady=3)
        holder = ttk.Frame(parent)
        holder.grid(row=row, column=1, columnspan=2, sticky='ew', pady=3)
        holder.columnconfigure(0, weight=1)
        syncing = {'busy': False}

        def slid(value):
            if not syncing['busy']:
                var.set(f'{round(float(value) * 2) / 2:g}')
        scale = ttk.Scale(holder, from_=0.5, to=25, orient='horizontal', command=slid)
        scale.grid(row=0, column=0, sticky='ew', padx=(0, 8))
        entry = ttk.Entry(holder, textvariable=var, width=6)
        entry.grid(row=0, column=1)
        theme.live_validate(entry, var, (0.5, 50))

        def follow(*_):
            try:
                value = float(var.get())
            except ValueError:
                return
            syncing['busy'] = True
            try:
                scale.set(min(25, max(0.5, value)))
            finally:
                syncing['busy'] = False
        var.trace_add('write', follow)
        follow()
        self.entries['speed_tol'] = entry
        self.field_rows['speed_tol'] = [scale, entry]

    def print_cycle(self):
        if self.get('print_pattern') == 'Push / retract cycles':
            return self.get('print_a'), self.get('print_b')
        return None

    def rate_changed(self, *args):
        cyclic = self.print_cycle() is not None
        if cyclic:
            self.cycle_note.grid()
        else:
            self.cycle_note.grid_remove()
        for key in ('print_a', 'print_b'):
            for widget in self.field_rows[key]:
                if cyclic:
                    widget.grid()
                else:
                    widget.grid_remove()
        self.field_rows['step_rate_hz'][0].configure(
            text='Pulse frequency (Hz, both legs)' if cyclic else 'Pulse frequency (Hz)')
        auto = self.get('duration_auto') == '1'
        self.entries['duration'].configure(state='disabled' if auto else 'normal')

    def job_key(self):
        values = tuple(self.get(k) for k in self.job_fields)
        csv = Path(self.get('world_csv')).expanduser()
        fingerprint = hashlib.sha256(csv.read_bytes()).hexdigest() if csv.is_file() else None
        # A needle/TCP change invalidates plans and checks made with the old tool.
        tool = Path(self.get('workspace')).expanduser() / 'src/ur5e_toolheads/config/printing_tool.yaml'
        tool_print = hashlib.sha256(tool.read_bytes()).hexdigest() if tool.is_file() else None
        return values, fingerprint, tool_print

    def signature(self):
        p = Path(self.get('trajectory')).expanduser()
        if not p.is_file():
            return None
        return self.job_key(), hashlib.sha256(p.read_bytes()).hexdigest()

    def current_plan_info(self):
        filename = Path(self.get('trajectory')).expanduser()
        try:
            stat = filename.stat()
            key = (str(filename), stat.st_mtime_ns, stat.st_size)
        except OSError:
            self.plan_info, self.plan_info_key = None, None
            return None
        if key != self.plan_info_key:
            self.plan_info_key = key
            self.plan_info = read_plan_info(filename)
        if self.plan_info and self.plan_info['created'] is not None:
            self.plan_info['age'] = time.time() - self.plan_info['created']
        return self.plan_info

    def check_budgets(self, info=None):
        info = info or self.current_plan_info()
        if not info:
            return [], {}
        if self.print_cycle():
            integer(self.get('step_rate_hz'), 'Cycle frequency', 1, 5000)
            integer(self.get('print_a'), 'Push A', 1, 500000)
            integer(self.get('print_b'), 'Retract B', 1, 500000)
        return budget_problems(info['duration'], self.duration_budget(info), self.get('step_rate_hz'),
                               self.get('max_pulses'))

    def duration_budget(self, info=None):
        """Seconds passed to the executor: auto-sized from the saved plan unless overridden."""
        if self.get('duration_auto') == '1':
            info = info or self.current_plan_info()
            if info:
                return str(auto_duration(info['duration']))
        return self.get('duration')

    def refresh_lines(self):
        filename = Path(self.get('world_csv')).expanduser()
        try:
            stat = filename.stat()
            key = (str(filename), stat.st_mtime_ns, stat.st_size)
        except OSError:
            key = None
        if key == self.line_key:
            return
        self.line_key = key
        counts = csv_lines(filename) if key else {}
        self.entries['line'].configure(values=[str(k) for k in sorted(counts)] or ['0'])
        if counts:
            shown = ', '.join(f'{k}: {n} pts' for k, n in list(sorted(counts.items()))[:6])
            more = f' (+{len(counts) - 6} more)' if len(counts) > 6 else ''
            self.line_note.set(f'{len(counts)} line(s) in CSV — {shown}{more}')
            if self.get('line') not in {str(k) for k in counts}:
                self.variables['line'].set(str(min(counts)))
        else:
            self.line_note.set('No readable world CSV yet' if key is None else 'CSV has no line rows')

    def refresh_budget_hint(self):
        try:
            problems, suggestion = self.check_budgets()
        except ValueError as exc:
            problems, suggestion = [str(exc)], {}
        self.budget_suggestion = suggestion
        self.budget_hint.set(('Before checking: ' + '; '.join(problems)) if problems else '')
        if suggestion:
            self.budget_fix.grid()
        else:
            self.budget_fix.grid_remove()

    def apply_budget_fix(self):
        if not self.budget_suggestion:
            return
        for key, value in self.budget_suggestion.items():
            self.variables[key].set(value)
        self.log('GUI', 'Budgets updated: ' + ', '.join(f'{k}={v}' for k, v in self.budget_suggestion.items()) +
                 ' | planning again because budgets are part of the checked job')
        self.plan_path()

    def plan_path(self):
        lines = csv_lines(self.get('world_csv'))
        if lines:
            try:
                wanted = int(float(self.get('line')))
            except ValueError:
                wanted = None
            if wanted not in lines:
                raise ValueError(f'Line {self.get("line")} is not in the world CSV. Available lines: ' +
                                 ', '.join(str(k) for k in sorted(lines)[:20]))
        argv = plan(self.get('world_csv'), self.get('trajectory'), self.get('line'), self.get('speed'),
                    self.get('velocity'), self.get('acceleration'), self.get('eef_step'), self.get('avg_speed'),
                    self.get('speed_tol'))
        self.invalidate()
        submitted = self.job_key()

        def finished(code):
            success = code == 0 and submitted == self.job_key()
            self.gate.plan_finished(self.signature(), success)
            if success:
                self.plan_state.set('Planned | inspect in RViz, then run check-only')
                self.refresh_budget_hint()
            else:
                self.plan_state.set('Plan failed or job changed | execute is locked')
        self.run('Plan path', argv, callback=finished)

    def check_plan(self):
        sig = self.signature()
        if sig is None or sig != self.gate.planned:
            raise ValueError('Create a fresh successful plan for this exact job first')
        if self.plan_expired():
            raise ValueError(f'This plan is older than the executor accepts ({PLAN_MAX_AGE_SEC // 60} minutes). '
                             'Plan again.')
        problems, _ = self.check_budgets()
        if problems:
            self.refresh_budget_hint()
            raise ValueError('The executor would reject this run:\n• ' + '\n• '.join(problems) +
                             '\n\nUse “Apply suggested budgets and re-plan” on the Plan & Print tab.')
        argv = self.execution_args(False)

        def finished(code):
            success = code == 0 and sig == self.signature()
            self.gate.check_finished(sig, success)
            self.update_execute_button()
            self.plan_state.set('Checked | review RViz and acknowledge before execution' if self.gate.ready(sig)
                                else 'Check failed or job changed | execute is locked')
        self.gate.checked = None
        self.update_execute_button()
        self.run('Check plan', argv, callback=finished)

    def execution_args(self, execute):
        return execution(self.session(), self.get('trajectory'), execute,
                         self.extrude.get() if execute else False, self.confirmed.get(),
                         self.duration_budget(),
                         self.get('step_rate_hz'), self.get('max_pulses'), self.get('start_tolerance'),
                         cycle=self.print_cycle())

    def execute_plan(self):
        if not self.gate.ready(self.signature()):
            raise ValueError('Run Plan and Check successfully for this exact job before executing')
        if self.plan_expired():
            self.update_execute_button()
            raise ValueError(f'This plan has expired (the executor accepts plans up to '
                             f'{PLAN_MAX_AGE_SEC // 60} minutes old). Plan and check again.')
        if not self.confirmed.get():
            raise ValueError('Review RViz and acknowledge the checklist first')
        self.require_tool()
        if self.session().simulation and not self.mock_isolated.get():
            raise ValueError('Confirm mock isolation on the Session tab')
        if self.extrude.get() and self.rec.domain == self.session().domain:
            self.rec.drain()
            if self.rec.plunge_issues and time.monotonic()-self.rec.last <= .5:
                # A known preflight refusal should not consume a checked plan.
                raise ValueError('Syringe blocked\n' + '\n'.join(self.rec.plunge_issues))
        argv = self.execution_args(True)
        self.run('Execute plan', argv, kind='motion')
        self.gate.invalidate()
        self.confirmed.set(False)
        self.extrude.set(False)
        self.plan_state.set('Execution requested | this plan is consumed; replan before the next run')

    def pump_page(self):
        p = self.pages['5  Syringe']
        self.instrument_card(p)
        pump = self.card(p, 'Manual syringe motion', 'Physical mode only. Steps are driver pulses. '
                         'Position is counted from commanded steps. No encoder is installed.')
        modes = ('Dispense / retract', 'Push / retract cycles')
        mode = self.field(pump, 'pump_mode', 'Mode', modes[0], choices=modes)
        basis = self.field(pump, 'pump_basis', 'Set by', 'Steps', choices=('Steps', 'Time'))
        self.field(pump, 'pump_direction', 'Direction', 'Push', choices=('Push', 'Retract'))
        self.field(pump, 'pump_seconds', 'Duration (s)', '1', numeric=(0, 1000))
        self.field(pump, 'pump_steps', 'Signed motor steps', '-10', numeric=(-500000, 500000, True))
        self.field(pump, 'pump_hz', 'Pulse frequency (Hz)', '200', numeric=(1, 5000, True))
        self.field(pump, 'cycle_a', 'Push A (steps)', '10', numeric=(1, 500000))
        self.field(pump, 'cycle_b', 'Retract B (steps)', '5', numeric=(1, 500000))
        self.field(pump, 'cycle_n', 'Complete cycles', '1', numeric=(1, 250000))
        self.field(pump, 'cycle_hz', 'Pulse rate, both legs (Hz)', '100', numeric=(1, 5000))
        self.pump_summary = tk.StringVar()
        ttk.Label(pump, textvariable=self.pump_summary, style='Note.TLabel', wraplength=780,
                  justify='left').grid(row=pump.grid_size()[1], column=0, columnspan=3, sticky='w', pady=6)
        self.checkbox(pump, 'I verified direction, free stroke, clear nozzle and independent pump power stop', self.pump_confirmed)
        start, _ = self.buttons(pump, [('Dispense / retract', self.dispense_pump),
                                       ('Pump STOP', lambda: self.request_stop(pump_only=True))],
                                primary=('Dispense / retract',))
        regular = ('pump_basis', 'pump_hz')
        timed = ('pump_direction', 'pump_seconds')
        manual = regular + timed + ('pump_steps',)
        self.cycle_fields = ('cycle_a', 'cycle_b', 'cycle_n', 'cycle_hz')

        def refresh(*_):
            self.pump_confirmed.set(False)
            cycling = mode.get() == modes[1]
            visible = self.cycle_fields if cycling else regular + (timed if basis.get() == 'Time' else ('pump_steps',))
            for key in manual + self.cycle_fields:
                for widget in self.field_rows[key]:
                    if key in visible:
                        widget.grid()
                    else:
                        widget.grid_remove()
            start.configure(text='Run cycles' if cycling else modes[0], state='normal')
            if not cycling:
                if basis.get() == 'Steps':
                    self.pump_summary.set('Ramped motion, up to 1000 s. With the lab wiring, negative steps push and positive steps retract.')
                    return
                try:
                    steps = self.manual_steps()
                    self.pump_summary.set(f'{steps:+,} steps • Approximate duration including ramps (max 1000 s). '
                                          'Short moves may not reach the selected frequency.')
                except ValueError as exc:
                    self.pump_summary.set(str(exc))
                    start.configure(state='disabled')
                return
            try:
                _, summary = cycle_settings(*(self.get(k) for k in self.cycle_fields))
            except ValueError as exc:
                summary = str(exc)
                start.configure(state='disabled')
            self.pump_summary.set('V4+ firmware required. Push A, retract B, repeat at fixed rate without ramping.'
                                  ' Maximum 1000 s on V6, 100 s on V4/V5. Start unloaded at low speed.\n' + summary)

        for key in ('pump_mode',) + manual + self.cycle_fields:
            self.variables[key].trace_add('write', refresh)
        refresh()
        self.force_card(p)
        tool = self.card(p, 'Firmware and tool configuration', 'Use the firmware guide for serial tests/watchdog '
                         'controls. The console does not disable watchdogs or change calibration flags. Do not open '
                         'Serial Monitor while ROS owns the port. These reads stop by themselves after a few seconds.')
        self.buttons(tool, [('Read current syringe status',
                             lambda: self.diagnostic('Syringe status', ['ros2', 'topic', 'echo', '/syringe/status', '--once'], 10)),
                            ('Inspect tool0 > tip TF',
                             lambda: self.diagnostic('TCP transform', ['ros2', 'run', 'tf2_ros', 'tf2_echo', 'tool0', 'probe_tcp'], 6))])

    def manual_steps(self):
        if self.get('pump_basis') == 'Time':
            return timed_steps(self.get('pump_seconds'), self.get('pump_hz'), self.get('pump_direction'))
        return self.get('pump_steps')

    def dispense_pump(self):
        if self.get('pump_mode') == 'Push / retract cycles':
            argv = cycle_pump(self.session(), *(self.get(k) for k in self.cycle_fields),
                              acknowledged=self.pump_confirmed.get())
            self.run('Pump cycles', argv, kind='motion')
        else:
            argv = dispense(self.session(), self.manual_steps(), self.get('pump_hz'), self.pump_confirmed.get())
            self.run('Pump dispense', argv, kind='motion')
        self.pump_confirmed.set(False)

    def diagnostic(self, name, argv, seconds):
        """Read-only commands are time-bounded so they can never hold the console."""
        self.run(name, bounded(argv, seconds) if shutil.which('timeout') else argv)

    def diagnostic_with_callback(self, name, argv, seconds, callback):
        self.run(name, bounded(argv, seconds) if shutil.which('timeout') else argv, callback=callback)

    def diagnostics_page(self):
        p = self.pages['6  Diagnostics']
        live = self.card(p, 'Inspect the live system', 'Read-only. Each command stops by itself after a few seconds.')
        self.buttons(live, [('Nodes', lambda: self.diagnostic('Nodes', ['ros2', 'node', 'list'], 10)),
                            ('Controllers', lambda: self.diagnostic('Controllers', ['ros2', 'control', 'list_controllers'], 10)),
                            ('Joint state', lambda: self.diagnostic('Joints', ['ros2', 'topic', 'echo', '/joint_states', '--once'], 10)),
                            ('Topics', lambda: self.diagnostic('Topics', ['ros2', 'topic', 'list'], 10))])
        cloud = self.card(p, 'Point-cloud processing', 'Uses existing default cloud topics. Centroid/bounds are not '
                          'object pose registration. Camera acquisition is optional and must match the actual topic '
                          'namespace. These run in the background; stop them from Owned processes.')
        self.buttons(cloud, [('Launch RealSense', lambda: self.run('RealSense', ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py', 'pointcloud.enable:=true', 'align_depth.enable:=true'], background=True)),
                             ('Start cloud preprocessing', lambda: self.run('Cloud preprocessing', ros_run('ur5e_perception', 'pointcloud_preprocessor'), background=True)),
                             ('Start segmentation', lambda: self.run('Cloud segmentation', ros_run('ur5e_perception', 'table_object_segmenter'), background=True)),
                             ('Start measurement', lambda: self.run('Cloud measurement', ros_run('ur5e_perception', 'object_measurement'), background=True))])
        self.card(p, 'Scope of this console', 'C++ multi-line saddle execution, automatic registration, '
                          'embedded 3D viewing, firmware flashing and calibration editing remain separate workflows. '
                          'This console exposes the bounded Python planning/execution route.')

    # ------------------------------------------------------------- processes
    def run(self, name, argv, background=False, kind='command', callback=None, session=None, stop=False):
        s = session or self.session()
        if not stop:
            if self.closing:
                raise ValueError('The console is shutting down')
            if self.task is not None:
                raise ValueError(f'“{self.task}” is still running. Wait for it, or interrupt it under '
                                 'Session › Owned processes, before starting another step.')
            for job in self.processes.jobs.values():
                if job.kind == 'background' and job.session != s:
                    raise ValueError('Stop owned background processes before changing mode, domain or workspace')
            if kind == 'motion' and self.processes.moving():
                raise ValueError('Another motion operation is running')
            if self.processes.moving():
                raise ValueError('Wait for motion to stop before starting another workflow')
        for binary in {argv[0], 'ros2'} if 'ros2' in argv[:5] else {argv[0]}:
            if not shutil.which(binary):
                raise ValueError(f'{binary} is not on PATH; source ROS or install uv as appropriate')
        if 'ros2' in argv[:5] and not stop:
            expected = Path(s.workspace) / 'install'
            prefixes = [Path(v).resolve() for v in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if v]
            if not any(prefix == expected or expected in prefix.parents for prefix in prefixes):
                raise ValueError(f'The selected workspace is not sourced. Close the GUI, source {expected}/setup.bash, then relaunch.')
        self.log(name, f'[domain {s.domain}, {s.mode}] '+shlex.join(argv), tag='cmd')
        self.processes.start(name, argv, s, 'background' if background else kind)
        if name == 'Robot stack':
            from .tool_config import geometry_print
            self.stack_tool_print = geometry_print(s.workspace)
        if self.mock_window and self.mock_window.session == s and not stop:
            self.mock_window.started_job(name)
        if not background and not stop:
            self.task = name
            self.failure.set('')
        if callback:
            self.callbacks[name] = callback
        self.refresh_jobs()
        self.status.set(f'{s.mode.upper()} | {name}')
        self.update_execute_button()

    def request_stop(self, pump_only=False, session=None):
        # Dispatch to original motion domains even if settings were edited mid-run.
        moving = [job for job in self.processes.moving() if session is None or job.session == session]
        try:
            sessions = set(job.session for job in moving) or {session or self.session()}
            for s in sessions:
                for argv in (stop_commands()[1:] if pump_only else stop_commands()):
                    self.sequence += 1
                    self.run(f'STOP request {self.sequence}', ['timeout', '--signal=INT', '--kill-after=2s', '8s', *argv], session=s, stop=True)
            for job in moving:
                if not pump_only or job.name in ('Pump dispense', 'Pump cycles', 'Pump seek_top', 'Pump seek_bottom', 'Pump press'):
                    self.processes.interrupt(job.name)
            self.log('STOP', 'Requests sent; watch hardware and acknowledgements. Use physical stops if motion continues.', tag='warn')
        except (ValueError, OSError) as exc:
            messagebox.showerror('Stop request could not be sent', str(exc)+'\nUse the physical robot and independent pump stops.')

    def selected_job(self):
        selected = self.job_tree.selection()
        if not selected:
            raise ValueError('Select a process in the Owned processes list first')
        return selected[0]

    def interrupt_selected(self):
        name = self.selected_job()
        job = self.processes.jobs.get(name)
        if job and job.kind == 'motion':
            self.request_stop()
        elif job:
            if name in ('Robot stack', 'Syringe controller'):
                if self.processes.moving():
                    raise ValueError('Stop active motion before shutting down a controller')
                if not messagebox.askyesno('Shut down controller?', f'Interrupt {name}? Confirm robot and pump are stopped.'):
                    return
                self.invalidate()
            self.processes.interrupt(name)
            self.log('GUI', f'Interrupt (SIGINT) sent to {name}')
            self.refresh_jobs()

    def force_selected(self):
        name = self.selected_job()
        job = self.processes.jobs.get(name)
        if not job:
            return
        if job.kind == 'motion':
            raise ValueError('Motion clients are stopped with REQUEST ROBOT + PUMP STOP so their cleanup runs.')
        if name in ('Robot stack', 'Syringe controller') and not messagebox.askyesno(
                'Force stop?', f'Force-stop {name}? Use this only if Interrupt did not shut it down. '
                'Confirm the robot and pump are stopped.', default='no'):
            return
        sig = self.processes.force(name)
        if sig is not None:
            self.log('GUI', f'Sent {sig.name} to {name}', tag='warn')
        self.refresh_jobs()

    def shutdown_background(self):
        names = [n for n, j in self.processes.jobs.items() if j.kind != 'motion']
        if not names:
            self.log('GUI', 'No owned background processes are running')
            return
        if self.processes.moving():
            raise ValueError('Stop active motion first')
        if not messagebox.askyesno('Shut down owned processes?', 'Interrupt these processes?\n\n• ' +
                                   '\n• '.join(names) + '\n\nConfirm the robot and pump are stopped.', default='no'):
            return
        self.invalidate()
        for name in names:
            self.processes.interrupt(name)
        self.log('GUI', 'Interrupt sent to: ' + ', '.join(names))
        self.refresh_jobs()

    def refresh_jobs(self):
        tree = getattr(self, 'job_tree', None)
        if tree is None:
            return
        selected = tree.selection()
        now = time.monotonic()
        existing = set(tree.get_children())
        for name, job in self.processes.jobs.items():
            state = 'running'
            if job.interrupted is not None:
                waited = now - job.interrupted
                last = job.signals[-1].name if job.signals else 'SIGINT'
                state = f'{last} sent {waited:.0f}s ago' + (' – try Force stop' if waited > 8 and job.kind != 'motion' else '')
            values = (job.kind, f'{job.session.mode} / {job.session.domain}', theme.duration(job.elapsed(now)), state)
            if name in existing:
                tree.item(name, values=values)
                existing.discard(name)
            else:
                tree.insert('', 'end', iid=name, text=name, values=values)
        for name in existing:
            tree.delete(name)
        if selected and tree.exists(selected[0]):
            tree.selection_set(selected[0])

    # ------------------------------------------------------------------- logs
    @staticmethod
    def classify(name, text, tag=None):
        if tag:
            return tag
        lowered = text.lower()
        if ('[error]' in lowered or 'traceback' in lowered or 'error:' in lowered or 'aborted' in lowered
                or 'failed' in lowered or 'exception' in lowered) and 'no 3d sensor plugin' not in lowered:
            return 'error'
        if '[warn' in lowered or 'warning' in lowered:
            return 'warn'
        if name in ('GUI', 'STOP'):
            return 'gui'
        return ''

    def log(self, name, text, tag=None):
        text = re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', text)
        tag = self.classify(name, text, tag)
        if hasattr(self, 'rec'):
            self.rec.event(name, text, mark=tag in ('cmd', 'error', 'warn', 'ok') or name == 'STOP')
        self.log_lines.append((name, text, tag))
        if len(self.log_lines) > LOG_LIMIT:
            del self.log_lines[:len(self.log_lines) - LOG_LIMIT]
        if not hasattr(self, 'logs'):
            return
        if self.errors_only.get() and tag not in ('error', 'warn'):
            return
        self.logs.configure(state='normal')
        self.logs.insert('end', f'[{name}] {text}\n', tag or ())
        lines = int(self.logs.index('end-1c').split('.')[0])
        if lines > LOG_LIMIT:
            self.logs.delete('1.0', f'{lines-LOG_LIMIT}.0')
        if self.autoscroll.get():
            self.logs.see('end')
        self.logs.configure(state='disabled')

    def render_log(self):
        self.logs.configure(state='normal')
        self.logs.delete('1.0', 'end')
        for name, text, tag in self.log_lines:
            if self.errors_only.get() and tag not in ('error', 'warn'):
                continue
            self.logs.insert('end', f'[{name}] {text}\n', tag or ())
        self.logs.see('end')
        self.logs.configure(state='disabled')

    def clear_log(self):
        self.log_lines.clear()
        self.render_log()

    def save_log(self):
        filename = filedialog.asksaveasfilename(defaultextension='.log', initialfile='surface_printing_console.log')
        if filename:
            Path(filename).write_text(''.join(f'[{n}] {t}\n' for n, t, _ in self.log_lines))
            self.log('GUI', f'Log saved to {filename}')

    # ------------------------------------------------------------ indicators
    def update_indicators(self):
        p = self.palette
        mode = self.get('mode')
        physical = mode == 'physical'
        self.mode_badge.configure(text=mode.upper(), bg=p['physical'] if physical else p['mock'], fg='white')
        self.domain_badge.configure(text=f'DOMAIN {self.get("domain")}')
        try:
            expected = Path(self.get('workspace')).expanduser().resolve() / 'install'
            prefixes = [Path(v).resolve() for v in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if v]
            sourced = any(prefix == expected or expected in prefix.parents for prefix in prefixes)
        except (OSError, RuntimeError):
            sourced = False
        ros = bool(shutil.which('ros2'))
        text, colour = (('WORKSPACE SOURCED', p['ok']) if ros and sourced else
                        ('ROS SOURCED · WORKSPACE NOT', p['warn']) if ros else ('ROS NOT SOURCED', p['danger']))
        self.ros_badge.configure(text=text, bg=colour, fg='white')
        tool = getattr(self, 'tool', None)
        if tool is not None:
            if tool.config is None:
                text, colour = 'TOOL FILE MISSING', p['danger']
            elif tool.stack_outdated():
                text, colour = 'TOOL CHANGED · RESTART STACK', p['warn']
            elif tool.calibrated():
                text, colour = 'TOOL CONFIRMED', p['ok']
            else:
                text, colour = 'TOOL NOT CONFIRMED', p['danger'] if physical else p['warn']
            self.tool_badge.configure(text=text, bg=colour, fg='white')

    def update_steps(self):
        path_ok = Path(self.get('world_csv')).expanduser().is_file()
        try:
            sig = self.signature()
        except OSError:
            sig = None
        planned = sig is not None and sig == self.gate.planned
        checked = planned and self.gate.ready(sig)
        expired = self.plan_expired()
        states = {'path': path_ok, 'plan': planned and not expired, 'check': checked and not expired,
                  'review': self.confirmed.get(), 'execute': self.task == 'Execute plan'}
        for key, label in self.step_labels.items():
            label.configure(style='StepDone.TLabel' if states[key] else 'StepTodo.TLabel')
        if expired and planned:
            self.step_labels['plan'].configure(style='StepBad.TLabel')

    def clock(self):
        """1 Hz: plan expiry countdown, step strip, process timers. Never raises."""
        try:
            info = self.current_plan_info() if self.gate.planned is not None else None
            if info and info['age'] is not None and self.gate.planned is not None:
                left = PLAN_MAX_AGE_SEC - EXPIRY_MARGIN_SEC - info['age']
                if left > 0:
                    self.expiry.set(f'Plan valid for {theme.duration(left)}')
                else:
                    self.expiry.set('Plan expired – plan again')
                    if self.gate.planned is not None and 'expired' not in self.plan_state.get():
                        self.plan_state.set(f'Plan expired (executor accepts ≤{PLAN_MAX_AGE_SEC // 60} min) | '
                                            'plan and check again')
            else:
                self.expiry.set('')
            if info:
                speed = info.get('speed')
                self.plan_summary.set(
                    f'Saved plan: {info["duration"]:.1f} s motion'
                    + (f', {info["points"]} trajectory points' if info.get('points') else '')
                    + (f', {float(speed):g} mm/s' if isinstance(speed, (int, float)) else '')
                    + (f', line {info["line_id"]}' if info.get('line_id') is not None else '')
                    + (f'\nPlanned speed: peak {info["peak"]:.2f} mm/s, {100 * info["coverage"]:.0f}% of the path '
                       f'within ±{100 * (info.get("tolerance") or 0.05):g}% of target' if isinstance(info.get('peak'), (int, float)) and
                       isinstance(info.get('coverage'), (int, float)) else '')
                    + (f'\nDuration budget sent: {self.duration_budget(info)} s'
                       if self.get('duration_auto') == '1' else '')
                    + ('' if self.gate.planned is not None else ' (not from this session’s current job)'))
            else:
                self.plan_summary.set('No plan yet.')
            if self.task:
                job = self.processes.jobs.get(self.task)
                if job:
                    self.status.set(f'{self.get("mode").upper()} | {self.task} · {theme.duration(job.elapsed())}')
            self.update_execute_button()
            self.refresh_jobs()
            self.update_indicators()
            self.refresh_lines()
            if hasattr(self, 'tool'):
                self.tool.tick()
        except Exception:  # noqa: BLE001 - a display refresh must never stop the clock
            self.log('GUI', 'Display refresh error: ' + traceback.format_exc(limit=1).strip().splitlines()[-1], tag='error')
        finally:
            self.clock_after = self.root.after(1000, self.clock)

    def poll(self):
        # Bound work per tick so chatty ROS output cannot starve stop-button events.
        try:
            self.poll_instruments()
            for _ in range(200):
                try:
                    event, name, value = self.processes.events.get_nowait()
                except queue.Empty:
                    break
                try:
                    self.handle_event(event, name, value)
                except Exception:  # noqa: BLE001 - keep reading output whatever a handler does
                    self.log('GUI', f'Internal error while handling {name}: ' +
                             traceback.format_exc(limit=2).strip().splitlines()[-1], tag='error')
                    if event == 'exit':
                        if self.task == name:
                            self.task = None
                        self.invalidate()
        finally:
            self.poll_after = self.root.after(100, self.poll)

    def handle_event(self, event, name, value):
        if event == 'log':
            if name == 'Mock telemetry' and value.startswith('MOCK_STATE '):
                if self.mock_window:
                    try:
                        self.mock_window.feedback.accept(value)
                    except (ValueError, TypeError, json.JSONDecodeError) as exc:
                        self.log(name, str(exc))
            else:
                self.log(name, value)
                job = self.processes.jobs.get(name)
                if self.mock_window and job and job.session == self.mock_window.session:
                    self.mock_window.append(name, value)
            return
        job = self.processes.reap(name)
        if self.task == name:
            self.task = None
        reason = failure_reason(job.tail) if (job and value) else ''
        if name == 'Robot stack' and hasattr(self, 'tool'):
            self.tool.stack_exited()
        outcome = action_outcome(name, job.tail) if (job and value == 0) else ''
        if value == 0 and outcome:
            # ros2 CLI exits 0 even when a goal is rejected/aborted or STOP is refused.
            self.log(name, outcome, tag='error')
            self.last_failure = f'{name}: {outcome}'
            self.failure.set(self.last_failure)
        elif value == 0:
            self.log(name, 'Exited with code 0', tag='ok')
        elif job and job.interrupted is not None:
            self.log(name, f'Stopped after interrupt (exit code {value})', tag='warn')
        elif job and job.argv_timeout(value) and not name.startswith('STOP request'):
            self.log(name, 'Finished (time limit reached)', tag='gui')
        else:
            self.log(name, f'Exited with code {value}' + (f' – {reason}' if reason else ''), tag='error')
            if not name.startswith('STOP request') and job and job.kind != 'background':
                self.last_failure = f'{name} failed: {reason}' if reason else f'{name} failed (exit {value})'
                self.failure.set(self.last_failure)
        callback = self.callbacks.pop(name, None)
        try:
            if callback:
                try:
                    callback(value)
                except (ValueError, OSError) as exc:
                    self.log('GUI', str(exc))
                    self.invalidate()
            if value and reason and name in ('Plan path', 'Check plan', 'Execute plan'):
                self.plan_state.set(f'{name} failed: {reason}')
                self.failure.set('')  # already shown on the left; avoid a duplicate
            if self.mock_window and job and job.session == self.mock_window.session:
                self.mock_window.finished_job(name, value, reason)
            if job and job.kind == 'background':
                self.invalidate()
            if name.startswith('STOP request'):
                self.invalidate()
        finally:
            self.refresh_jobs()
            self.update_execute_button()
            self.status.set(self.get('mode').upper()+' | Ready' if not self.task else self.task)
            if self.closing and not self.processes.jobs:
                self.finish_close()

    def close(self):
        if self.processes.moving():
            self.request_stop()
            messagebox.showinfo('Stop requested', 'The console stays open while a motion process is running. '
                                'Confirm physical cessation and wait for the process to exit before closing.')
            return
        if self.processes.jobs:
            names = list(self.processes.jobs)
            if not messagebox.askyesno('Shut down and close?', 'This console still owns:\n\n• ' + '\n• '.join(names) +
                                       '\n\nInterrupt them and close when they have exited? Confirm the robot and '
                                       'pump are stopped first.', default='no'):
                return
            self.closing = True
            self.invalidate()
            for name in names:
                self.processes.interrupt(name)
            self.status.set('Closing | waiting for owned processes to exit')
            self.log('GUI', 'Closing: interrupt sent to ' + ', '.join(names) +
                     '. The window closes once they exit; use Force stop if one hangs.', tag='warn')
            return
        self.finish_close()

    def finish_close(self):
        self.rec.stop.set()
        if self.rec.file:
            self.rec.finish('GUI closed')
        if self.mock_window:
            self.mock_window.close()
        for handle in (getattr(self, 'poll_after', None), getattr(self, 'clock_after', None)):
            if handle:
                try:
                    self.root.after_cancel(handle)
                except tk.TclError:
                    pass
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path.home()/'ur5e_ws')
    parser.add_argument('--pipeline', type=Path, default=Path.home()/'Surface_printing_path_generation_pipeline')
    args = parser.parse_args()
    try:
        root = tk.Tk(className='SurfacePrinting')
    except tk.TclError as exc:
        raise SystemExit('A graphical desktop is required. On Ubuntu install python3-tk and launch from the desktop session: '+str(exc))
    PrintingApp(root, str(args.workspace), str(args.pipeline))
    root.mainloop()


if __name__ == '__main__':
    main()
