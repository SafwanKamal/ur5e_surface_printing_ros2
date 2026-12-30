"""Validated argv builders. No shell, ROS imports, or implicit physical defaults."""
from dataclasses import dataclass
import math
from pathlib import Path
import os
import re
import time


def _bounds_text(low, high):
    if low is not None and high is not None:
        return f'between {low:g} and {high:g}'
    if low is not None:
        return f'at least {low:g}'
    if high is not None:
        return f'at most {high:g}'
    return 'finite'


def number(value, name, low=None, high=None):
    try:
        value = float(value)
    except (ValueError, TypeError) as exc:
        raise ValueError(f'{name} must be a number (got {str(value).strip()!r})') from exc
    if not math.isfinite(value) or (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(f'{name} must be {_bounds_text(low, high)} (got {value:g})')
    return value


def integer(value, name, low, high):
    result = number(value, name, low, high)
    if not result.is_integer():
        raise ValueError(f'{name} must be an integer')
    return int(result)


def path(value, name, exists=False):
    if not str(value).strip():
        raise ValueError(f'{name} is required')
    result = Path(value).expanduser().resolve()
    if exists and not result.is_file():
        raise ValueError(f'{name} does not exist: {result}')
    return str(result)


def ros_run(package, executable, **parameters):
    argv = ['ros2', 'run', package, executable]
    if parameters:
        argv.append('--ros-args')
        for name, value in parameters.items():
            if isinstance(value, bool):
                value = str(value).lower()
            argv.extend(['-p', f'{name}:={value}'])
    return argv


@dataclass(frozen=True)
class Session:
    mode: str
    domain: int
    workspace: str

    def __post_init__(self):
        if self.mode not in ('mock', 'physical'):
            raise ValueError('Choose mock or physical mode')
        integer(self.domain, 'ROS domain', 0, 232)
        if not Path(self.workspace).expanduser().is_dir():
            raise ValueError('Workspace must be an existing directory')

    @property
    def simulation(self):
        return self.mode == 'mock'

    def environment(self):
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = str(self.domain)
        return env


PLANAR_SHAPES = ('line', 'circle', 'square')
LEAD_SHAPES = ('lead_circle', 'lead_helix', 'column_tube')
SHAPES = PLANAR_SHAPES + ('tube',) + LEAD_SHAPES

# Which optional capture fields each shape uses (the GUI shows only these).
SHAPE_FIELDS = {
    'line': ('size', 'plane', 'direction', 'passes', 'angle', 'spacing'),
    'circle': ('size', 'plane', 'direction', 'passes', 'angle', 'spacing'),
    'square': ('size', 'plane', 'direction', 'passes', 'angle', 'spacing'),
    'tube': ('size', 'height', 'pitch', 'tube_step'),
    'lead_circle': ('lead_in', 'inner_diameter', 'bead_width', 'direction', 'passes', 'spacing'),
    'lead_helix': ('lead_in', 'inner_diameter', 'bead_width', 'height', 'pitch', 'tube_step'),
    'column_tube': ('lead_in', 'inner_diameter', 'bead_width', 'height', 'overlap',
                    'column_count', 'tube_step'),
}


def _direction(value):
    value = number(value, 'Direction')
    if value not in (-1, 1):
        raise ValueError('Direction must be -1 or +1')
    return value


def capture(session, shape, size, plane, direction, output, height, pitch, step, **options):
    """Build the argv for a current-pose path generator.

    The nine positional arguments are the original contract; newer generators
    and planar options (passes, angle, spacing) arrive as keyword options.
    """
    output = path(output, 'Path CSV')
    get = options.get
    if shape == 'tube':
        if number(pitch, 'Pitch', 0.01, 100) > number(height, 'Height', 0.01, 100):
            raise ValueError('Tube pitch cannot exceed height')
        return ros_run('surface_printing', 'make_tube_path',
                       simulation=session.simulation, diameter_mm=number(size, 'Diameter', 0.1, 100),
                       height_mm=number(height, 'Height', 0.01, 100),
                       pitch_mm=number(pitch, 'Pitch', 0.01, 100),
                       step_mm=number(step, 'Point spacing', 0.01, 1), output_path=output)
    if shape in LEAD_SHAPES:
        lead = number(get('lead_in', 10), 'Lead-in', 0, 100)
        inner = number(get('inner_diameter', 2), 'Inner diameter', 0.01, 100)
        bead = number(get('bead_width', 0.5), 'Bead width', 0, 10)
        if inner + bead > 100:
            raise ValueError('Inner diameter + bead width must be at most 100 mm')
        if shape == 'lead_circle':
            return ros_run('surface_printing', 'make_lead_circle_path',
                           lead_in_mm=lead, inner_diameter_mm=inner, bead_width_mm=bead,
                           spacing_mm=number(get('spacing', 0.1), 'Point spacing', 0.1, 2),
                           direction=_direction(direction),
                           passes=integer(get('passes', 1), 'Passes', 1, 100),
                           frame_id='world', link_name='probe_tcp', output_path=output)
        height = number(height, 'Height', 0.01, 100)
        step = number(step, 'Point spacing', 0.01, 1)
        if shape == 'lead_helix':
            if number(pitch, 'Pitch', 0.01, 100) > height:
                raise ValueError('Helix pitch cannot exceed height')
            return ros_run('surface_printing', 'make_lead_helix_path',
                           simulation=session.simulation, lead_in_mm=lead,
                           inner_diameter_mm=inner, bead_width_mm=bead, height_mm=height,
                           pitch_mm=number(pitch, 'Pitch', 0.01, 100), step_mm=step,
                           output_path=output)
        if bead <= 0:
            raise ValueError('Column tube needs a positive measured bead width')
        count = integer(get('column_count', 0), 'Column count', 0, 100000)
        if count and (count < 4 or count % 2):
            raise ValueError('Column count must be 0 (automatic) or an even integer of at least 4')
        return ros_run('surface_printing', 'make_column_tube_path',
                       simulation=session.simulation, lead_in_mm=lead,
                       inner_diameter_mm=inner, bead_width_mm=bead, height_mm=height,
                       overlap_fraction=number(get('overlap', 0.2), 'Overlap fraction', 0, 0.99),
                       column_count=count, step_mm=step, output_path=output)
    if shape not in PLANAR_SHAPES or plane not in ('xy', 'xz', 'yz'):
        raise ValueError('Unsupported shape or plane')
    return ros_run('surface_printing', 'make_demo_path', shape=shape,
                   size_mm=number(size, 'Size', 0.1, 100), plane=plane,
                   direction=_direction(direction),
                   passes=integer(get('passes', 1), 'Passes', 1, 100),
                   spacing_mm=number(get('spacing', 1), 'Point spacing', 0.1, 2),
                   angle_deg=number(get('angle', 0), 'Path angle', -360, 360),
                   frame_id='world', link_name='probe_tcp', output_path=output)


def plan(csv, output, line, speed, velocity, acceleration, step, average=None, tolerance=None):
    """Plan one line. ``speed`` is the TCP maximum; ``average`` the steady target."""
    maximum = number(speed, 'TCP speed', 0.1, 10)
    extra = {}
    if average not in (None, ''):
        target = number(average, 'Target TCP speed', 0.1, 10)
        if target > maximum:
            raise ValueError('Target TCP speed cannot exceed the maximum TCP speed')
        extra['average_cartesian_speed_mm_s'] = target
    if tolerance not in (None, ''):
        extra['speed_tolerance_percent'] = number(tolerance, 'Target-speed tolerance (%)', 0.5, 50)
    return ros_run('surface_printing', 'plan_surface_path',
                   csv_path=path(csv, 'World-meter CSV', True),
                   output_path=path(output, 'Saved plan'), frame_id='world',
                   link_name='probe_tcp', group_name='ur_manipulator',
                   line_id=integer(line, 'Line ID', 0, 100000),
                   cartesian_speed_mm_s=maximum,
                   velocity_scale=number(velocity, 'Velocity scale', 0.0001, 1),
                   acceleration_scale=number(acceleration, 'Acceleration scale', 0.0001, 1),
                   eef_step=number(step, 'EEF step', 0.00001, 0.01), **extra)


def custom_capture(session, spec_file, output):
    """Capture a parametric/oriented path (see surface_printing.path_builder)."""
    return ros_run('surface_printing', 'make_custom_path',
                   spec_path=path(spec_file, 'Path spec', True),
                   output_path=path(output, 'Path CSV'), simulation=session.simulation)


def auto_duration(plan_seconds, margin=5.0):
    """Duration budget sized from the saved plan: plan + stop reserve + margin."""
    return min(MAX_DURATION_SEC, math.ceil(plan_seconds + STOP_RESERVE_SEC + margin))


def csv_lines(filename):
    """{line_id: point count} for a world CSV; empty when unreadable."""
    import csv as _csv
    counts = {}
    try:
        with Path(filename).expanduser().open(newline='') as handle:
            for row in _csv.DictReader(handle):
                key = int(float(row.get('line_id') or 0))
                counts[key] = counts.get(key, 0) + 1
    except (OSError, ValueError, TypeError):
        return {}
    return counts


MAX_DURATION_SEC = 3600  # Executor runaway deadline; the GUI sizes it from the plan by default.
STOP_RESERVE_SEC = 3.0  # The executor adds this to the plan before checking budgets.
PLAN_MAX_AGE_SEC = 1200  # Passed to the executor as max_plan_age_sec (20 minutes).


def execution(session, trajectory, execute, extrude, confirmed, seconds,
              step_rate_hz=200, max_pulses=0, start_tolerance=None, cycle=None):
    if extrude and session.simulation:
        raise ValueError('Mock mode forbids extrusion')
    if execute and not session.simulation and not confirmed:
        raise ValueError('Physical motion requires the hardware checklist acknowledgement')
    rate = integer(step_rate_hz, 'Target pulse frequency', 1, 5000)
    settings = dict(step_rate_hz=float(rate), extrusion_direction=-1,
                    max_pulses=integer(max_pulses, 'Pulse budget', 0, 2147483647))
    if cycle is not None:
        settings.update(cycle_push_steps=integer(cycle[0], 'Push A', 1, 500000),
                        cycle_retract_steps=integer(cycle[1], 'Retract B', 1, 500000))
    if start_tolerance not in (None, ''):
        settings['start_tolerance_rad'] = number(start_tolerance, 'Start tolerance', 0.001, 0.03)
    return ros_run('surface_printing', 'execute_surface_print',
                   trajectory_path=path(trajectory, 'Saved plan', True),
                   simulation=session.simulation, execute=execute, extrude=extrude,
                   hardware_confirmed=bool(confirmed and not session.simulation),
                   max_duration_sec=number(seconds, 'Duration budget', 0.01, MAX_DURATION_SEC),
                   max_plan_age_sec=float(PLAN_MAX_AGE_SEC), **settings)


def budget_problems(plan_seconds, seconds, step_rate_hz, max_pulses):
    """Mirror the executor's execution-time budget test (plan + stop reserve).

    Returns (problems, suggestion) where suggestion maps GUI field keys to
    values that would satisfy the executor. An empty list means it passes.
    """
    need = plan_seconds + STOP_RESERVE_SEC
    problems, suggestion = [], {}
    seconds = number(seconds, 'Duration budget', 0.01, MAX_DURATION_SEC)
    if need > seconds:
        value = math.ceil(need + 1)
        problems.append(f'Duration budget {seconds:g} s is below the planned {plan_seconds:.1f} s '
                        f'+ {STOP_RESERVE_SEC:g} s stop reserve; use at least {value} s')
        suggestion['duration'] = str(value)
    rate = integer(step_rate_hz, 'Target pulse frequency', 1, 5000)
    pulses = integer(max_pulses, 'Pulse budget', 0, 2147483647)
    if pulses and math.ceil(need * rate) > pulses:
        value = math.ceil((need + 1) * rate)
        problems.append(f'Pulse budget {pulses} is below {math.ceil(need*rate)} pulses at {rate} Hz; '
                        f'use at least {value} or 0 (no count cap)')
        suggestion['max_pulses'] = str(value)
    return problems, suggestion


def read_plan_info(filename, now=None):
    """Summary of a saved plan YAML, or None when unreadable/not a v2 plan."""
    try:
        import yaml
        data = yaml.safe_load(Path(filename).expanduser().read_text())
        duration = float(data['duration_sec'])
        if not math.isfinite(duration) or duration <= 0:
            return None
    except Exception:  # noqa: BLE001 - any unreadable plan is simply 'unknown'
        return None
    check = data.get('tcp_speed_check') if isinstance(data.get('tcp_speed_check'), dict) else {}
    info = {'duration': duration, 'created': None, 'age': None,
            'points': None, 'line_id': data.get('line_id'),
            'speed': data.get('average_cartesian_speed_mm_s', data.get('cartesian_speed_mm_s')),
            'coverage': check.get('coverage_fraction'), 'peak': check.get('after_peak_mm_s'),
            'tolerance': check.get('tolerance_fraction'),
            'length': check.get('path_length_mm')}
    try:
        info['created'] = float(data['created_unix_sec'])
        info['age'] = (time.time() if now is None else now) - info['created']
    except (KeyError, TypeError, ValueError):
        pass
    try:
        info['points'] = len(data['trajectory']['joint_trajectory']['points'])
    except (KeyError, TypeError):
        pass
    return info


ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
_ERROR_PATTERNS = (
    re.compile(r'Demo aborted:\s*(.+)'),
    re.compile(r'\b(?:RuntimeError|ValueError|TimeoutError|KeyError|FileNotFoundError|'
               r'InvalidParameterTypeException|ParameterException)\b:?\s*(.+)'),
    re.compile(r'\[ERROR\]\s*\[[^\]]*\]\s*\[[^\]]*\]:\s*(.+)'),
    re.compile(r'^(?:error|Error|ERROR):\s*(.+)'),
)
_IGNORED_ERRORS = ('No 3D sensor plugin', '/recognize_objects not available')


def failure_reason(lines):
    """Best human-readable reason from a failed process's last output lines."""
    for line in reversed(list(lines)):
        text = ANSI.sub('', line).strip()
        if not text or any(token in text for token in _IGNORED_ERRORS):
            continue
        for pattern in _ERROR_PATTERNS:
            match = pattern.search(text)
            if match:
                return match.group(1).strip()[:300]
    for line in reversed(list(lines)):
        text = ANSI.sub('', line).strip()
        if text and 'Process exited with failure' not in text and not text.startswith('['):
            return text[:300]
    return ''



def action_outcome(name, lines):
    """Problem text for ros2 CLI calls that exit 0 on rejection, or ''.

    ``ros2 action send_goal`` returns 0 for rejected/aborted/canceled goals and
    ``ros2 service call`` returns 0 when a Trigger answers success=False.
    """
    text = '\n'.join(ANSI.sub('', line) for line in lines)
    if name in ('Pump dispense', 'Pump cycles'):
        if 'Goal was rejected' in text:
            if name == 'Pump cycles':
                return 'cycle goal REJECTED — check rate and controller status. Runs over 100 s need V6 (1000 s max)'
            return 'pump goal was REJECTED (busy, faulted, or outside the 1000 s / pulse limits)'
        if 'Action server is not available' in text:
            return 'pump action server is not available (is the syringe controller running?)'
        status = re.findall(r'Goal finished with status: (\w+)', text)
        if status and status[-1] != 'SUCCEEDED':
            message = re.findall(r"message: ['\"]?(.*?)['\"]?$", text, re.M)
            return f'pump goal {status[-1]}' + (f' – {message[-1]}' if message else '')
        if not status:
            return 'pump goal result unknown; check the syringe status'
    elif name.startswith('Pump ') and 'success=False' in text:
        details = re.findall(r"""message=(['"])(.*?)\1""", text)
        if details:
            reason = details[-1][1]
            if 'SEEK_TRAVEL_OR_STUCK' in reason:
                return 'Legacy firmware travel cap or opposite switch fault. ' + reason
            return reason
        return 'Pump command failed. See service response.'
    elif name.startswith('STOP request') and re.search(r'success=False', text):
        message = re.findall(r"message='([^']*)'", text)
        return 'STOP NOT CONFIRMED' + (f' – {message[-1]}' if message else '') + '; use the physical stops'
    return ''


def bounded(argv, seconds):
    """Run a diagnostic with a hard time limit so it cannot hold the console."""
    return ['timeout', '--signal=INT', '--kill-after=2s', f'{seconds:g}s', *argv]


def convert(source, output, xyz, rpy):
    source, output = path(source, 'Object-mm CSV', True), path(output, 'World CSV')
    if source == output:
        raise ValueError('Conversion output must differ from input')
    return ['ros2', 'run', 'surface_printing', 'convert_surface_csv', source, output,
            '--units', 'mm', '--xyz', *[str(number(v, 'Object translation')) for v in xyz],
            '--rpy-deg', *[str(number(v, 'Object rotation')) for v in rpy]]


def timed_steps(seconds, hz, direction):
    """Integrate the nominal symmetric MOVE ramp and round to a whole pulse."""
    try:
        from syringe_controller.motion_profile import START_RATE_HZ, ACCEL_PULSES_S2, move_duration
    except ImportError as exc:
        raise ValueError('Build and source syringe_controller to use timed moves') from exc
    duration = number(seconds, 'Duration (s)', 0, 1000)
    rate = integer(hz, 'Pulse frequency', 1, 5000)
    if direction not in ('Push', 'Retract'):
        raise ValueError('Choose Push or Retract')
    start = min(rate, START_RATE_HZ)
    ramp = min(duration / 2, (rate - start) / ACCEL_PULSES_S2)
    count = math.floor(start * duration + ACCEL_PULSES_S2 * ramp * (duration - ramp) + 0.5)
    if not count:
        raise ValueError('Duration too short for one step at this rate')
    if count > 500000:
        raise ValueError('Move exceeds 500,000 steps. Reduce duration or frequency.')
    # Near 1000 s the controller rounds each plateau interval up to whole µs.
    excess = move_duration(count, rate) - 1000
    if excess > 0:
        count -= math.ceil(excess * 1_000_000 / math.ceil(1_000_000 / rate))
    return -count if direction == 'Push' else count


def dispense(session, steps, hz, acknowledged):
    if session.simulation:
        raise ValueError('Pump motion is disabled in mock mode')
    if not acknowledged:
        raise ValueError('Acknowledge direction, free travel and clear nozzle before pump motion')
    steps = integer(steps, 'Signed motor steps', -500000, 500000)
    rate = integer(hz, 'Pulse frequency', 1, 5000)
    if not steps:
        raise ValueError('Motor steps cannot be zero')
    if abs(steps) > 1000 * rate:
        raise ValueError('Move exceeds 1000 seconds even before ramping')
    return ['ros2', 'action', 'send_goal', '/syringe/move_plunger',
            'syringe_interfaces/action/MovePlunger',
            f'{{steps: {steps}, step_rate_hz: {float(rate)}}}', '--feedback']


def cycle_settings(push, back, repeats, hz):
    try:
        from syringe_controller.cycles import cycle_profile
    except ImportError as exc:
        raise ValueError('Rebuild and source syringe_controller to use cycles') from exc
    a, b, n, rate = [integer(value, label, 1, limit) for value, label, limit in (
        (push, 'Push A', 500000), (back, 'Retract B', 500000),
        (repeats, 'Cycles', 250000), (hz, 'Pulse rate', 5000))]
    total, duration = cycle_profile(a, b, n, rate)
    net = n * (a - b)
    peak = a + max(0, (n - 1) * (a - b))
    summary = (f'{total:,} pulses  •  {duration:.3f} s nominal  •  Net {net:+,} steps'
               f'  •  Travel from start {min(0, net):+,} to {peak:+,} steps (push positive)')
    return dict(push_steps=a, retract_steps=b, cycles=n, step_rate_hz=rate), summary


def cycle_pump(session, push, back, repeats, hz, acknowledged):
    if session.simulation:
        raise ValueError('Pump motion is disabled in mock mode')
    if not acknowledged:
        raise ValueError('Verify direction and free travel over the entire cycle train')
    settings, _ = cycle_settings(push, back, repeats, hz)
    goal = ', '.join(f'{k}: {v}' for k, v in settings.items())
    return ['ros2', 'action', 'send_goal', '/syringe/cycle_plunger',
            'syringe_interfaces/action/CyclePlunger', '{' + goal + '}', '--feedback']


def stop_commands():
    return [['ros2', 'service', 'call', name, 'std_srvs/srv/Trigger', '{}']
            for name in ('/surface_printing/stop', '/syringe/stop')]


class PlanGate:
    """Execution is enabled only after a fresh successful check of this exact job."""
    def __init__(self):
        self.planned = None
        self.checked = None

    def invalidate(self):
        self.planned = self.checked = None

    def plan_finished(self, signature, success):
        self.planned = signature if success else None
        self.checked = None

    def check_finished(self, signature, success):
        self.checked = signature if success and signature == self.planned else None

    def ready(self, signature):
        return signature == self.planned == self.checked and signature is not None
