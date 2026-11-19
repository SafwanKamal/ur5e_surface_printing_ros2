"""Needle/TCP editing for printing_tool.yaml, shared by the GUI Tool tab. No ROS imports.

The geometry is the existing ``ur5e_toolheads.set_needle_tcp`` code, so the GUI
writes exactly what the command-line tool writes. Applying a new needle always
sets ``calibrated: false``; the physical executor and preflight refuse to run
until the operator confirms the measured tip in the GUI (``confirm``), which
sets it back to true. Every change keeps a timestamped backup outside the repo.
"""
import copy
from datetime import datetime
import math
import os
from pathlib import Path
import re
import sys
import tempfile

import yaml

TOOL_FILE = Path('src/ur5e_toolheads/config/printing_tool.yaml')
INSTALLED_FILE = Path('install/ur5e_toolheads/share/ur5e_toolheads/config/printing_tool.yaml')
BACKUP_DIR = Path.home() / '.local/share/surface_printing_gui/tool_backups'
PRESET_FILE = Path.home() / '.config/surface_printing_gui/tool_presets.yaml'
# Built-in choices. "flange" = axial flange-to-tip distance (mm), which also
# restores the CAD sideways offset; "length" = outlet-to-tip extension (mm).
BUILTIN_PRESETS = {
    'Short needle (108 mm flange-to-tip)': {'flange': 108.0},
    'Long needle (200 mm extension)': {'length': 200.0},
}
PRIMARY_PRESET = 'Short needle (108 mm flange-to-tip)'
# UR description: flange -> tool0 is rpy (pi/2, 0, pi/2), no translation.
FLANGE_TO_TOOL0_RPY = (math.pi / 2, 0.0, math.pi / 2)


def needle_module():
    try:
        from ur5e_toolheads import set_needle_tcp
        return set_needle_tcp
    except ImportError:
        pass
    source = Path(__file__).resolve().parents[2] / 'ur5e_toolheads'
    if (source / 'ur5e_toolheads' / 'set_needle_tcp.py').is_file():
        sys.path.insert(0, str(source))
        from ur5e_toolheads import set_needle_tcp
        return set_needle_tcp
    raise ImportError('ur5e_toolheads.set_needle_tcp is unavailable; build and source the workspace')


def tool_path(workspace):
    return Path(workspace).expanduser() / TOOL_FILE


def load(workspace):
    filename = tool_path(workspace)
    if not filename.is_file():
        raise ValueError(f'Tool configuration not found: {filename}')
    config = yaml.safe_load(filename.read_text())
    if not isinstance(config, dict):
        raise ValueError(f'{filename} is not a YAML mapping')
    return config


# ------------------------------------------------------------------- frames
def _matrix(xyz, rpy):
    r, p, y = (float(v) for v in rpy)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rot = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
           [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
           [-sp, cp * sr, cp * cr]]
    return [rot[0] + [float(xyz[0])], rot[1] + [float(xyz[1])], rot[2] + [float(xyz[2])], [0, 0, 0, 1]]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _inverse(t):
    rot = [[t[j][i] for j in range(3)] for i in range(3)]
    pos = [-sum(rot[i][k] * t[k][3] for k in range(3)) for i in range(3)]
    return [rot[0] + [pos[0]], rot[1] + [pos[1]], rot[2] + [pos[2]], [0, 0, 0, 1]]


def tip_in_tool0(config, tcp_xyz=None, tcp_rpy=None):
    """Expected tool0 -> probe_tcp translation (m), as tf2_echo reports it."""
    flange_tool0 = _matrix((0, 0, 0), FLANGE_TO_TOOL0_RPY)
    mount = _matrix(config.get('mount_xyz', (0, 0, 0)), config.get('mount_rpy', (0, 0, 0)))
    tcp = _matrix(tcp_xyz or config['tcp_xyz'], tcp_rpy or config.get('tcp_rpy', (0, 0, 0)))
    total = _mul(_mul(_inverse(flange_tool0), mount), tcp)
    return [total[i][3] for i in range(3)]


def describe(config):
    tip = tip_in_tool0(config)
    return {'needle_length_mm': float(config.get('needle_length_mm', 0.0)),
            'tcp_xyz': [float(v) for v in config['tcp_xyz']],
            'tcp_rpy': [float(v) for v in config.get('tcp_rpy', (0, 0, 0))],
            'flange_to_tip_mm': tip[2] * 1000.0, 'sideways_mm': math.hypot(tip[0], tip[1]) * 1000.0,
            'calibrated': config.get('calibrated') is True, 'enabled': config.get('enabled') is True}


# ------------------------------------------------------------------ preview
def preview(config, length_mm=None, flange_mm=None):
    """New TCP for a needle extension or a flange-to-tip distance; validates both."""
    module = needle_module()
    if (length_mm is None) == (flange_mm is None):
        raise ValueError('Give either a needle extension or a flange-to-tip distance')
    if flange_mm is not None:
        flange_mm = float(flange_mm)
        length_mm = module.needle_for_flange_distance(config, flange_mm)
    length_mm = float(length_mm)
    xyz, rpy = module.calculate_tcp(config, length_mm)
    old = tip_in_tool0(config)
    new = tip_in_tool0(config, xyz, rpy)
    return {'needle_length_mm': length_mm, 'tcp_xyz': list(xyz), 'tcp_rpy': list(rpy),
            'flange_to_tip_mm': new[2] * 1000.0, 'sideways_mm': math.hypot(new[0], new[1]) * 1000.0,
            'shift_mm': [(n - o) * 1000.0 for n, o in zip(new, old)]}


# -------------------------------------------------------------------- write
def _backup(filename):
    BACKUP_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    target = BACKUP_DIR / f'printing_tool.{stamp}.yaml.bak'
    target.write_bytes(Path(filename).read_bytes())
    return target


def _write(filename, config):
    filename = Path(filename).resolve()
    fd, name = tempfile.mkstemp(prefix=filename.name + '.', dir=filename.parent)
    try:
        with os.fdopen(fd, 'w') as handle:
            yaml.safe_dump(config, handle, sort_keys=False)
        os.replace(name, filename)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def apply(workspace, result):
    """Write a previewed needle; sets calibrated=false. Returns the backup path."""
    filename = tool_path(workspace)
    config = load(workspace)
    backup = _backup(filename)
    updated = copy.deepcopy(config)
    updated.update(tcp_xyz=[float(v) for v in result['tcp_xyz']],
                   tcp_rpy=[float(v) for v in result['tcp_rpy']],
                   needle_length_mm=float(result['needle_length_mm']), calibrated=False)
    # Matches set_needle_tcp: an axial-nozzle envelope no longer describes this tool.
    updated.pop('axial_nozzle_length_mm', None)
    updated.pop('axial_nozzle_radius_mm', None)
    _write(filename, updated)
    return backup


def confirm(workspace, live_tip_m, tolerance_mm=0.5):
    """Mark the tool calibrated after the live TF matched the configuration."""
    config = load(workspace)
    if config.get('enabled') is not True:
        raise ValueError('printing_tool.yaml has enabled: false; enable the tool first')
    if live_tip_m is None:
        raise ValueError('Check the live TCP first: the robot stack must publish tool0 -> probe_tcp')
    expected = tip_in_tool0(config)
    error = math.dist(expected, live_tip_m) * 1000.0
    if error > tolerance_mm:
        raise ValueError(f'The live TCP differs from the file by {error:.2f} mm. Restart the robot stack '
                         'so it loads the current printing_tool.yaml, then check again.')
    backup = _backup(tool_path(workspace))
    config['calibrated'] = True
    _write(tool_path(workspace), config)
    return backup


def geometry_print(workspace):
    """Fingerprint of everything the robot model reads (calibrated flag excluded)."""
    import hashlib
    try:
        config = load(workspace)
    except (ValueError, OSError):
        return None
    config.pop('calibrated', None)
    return hashlib.sha256(yaml.safe_dump(config, sort_keys=True).encode()).hexdigest()


def install_is_linked(workspace):
    """True when the installed YAML is the source file (symlink install)."""
    workspace = Path(workspace).expanduser()
    installed = workspace / INSTALLED_FILE
    try:
        return installed.resolve() == tool_path(workspace).resolve()
    except OSError:
        return False


# ------------------------------------------------------------------ presets
def presets():
    result = {name: dict(value) for name, value in BUILTIN_PRESETS.items()}
    try:
        stored = yaml.safe_load(PRESET_FILE.read_text()) or {}
        for name, value in stored.items():
            if isinstance(value, dict) and (('length' in value) ^ ('flange' in value)):
                result[str(name)] = {k: float(v) for k, v in value.items() if k in ('length', 'flange')}
    except (OSError, yaml.YAMLError, TypeError, ValueError):
        pass
    return result


def save_preset(name, value):
    name = str(name).strip()
    if not name:
        raise ValueError('Give the preset a name')
    if name in BUILTIN_PRESETS:
        raise ValueError('That name is a built-in preset')
    try:
        stored = yaml.safe_load(PRESET_FILE.read_text()) or {}
    except (OSError, yaml.YAMLError):
        stored = {}
    stored[name] = {k: float(v) for k, v in value.items()}
    PRESET_FILE.parent.mkdir(parents=True, exist_ok=True)
    PRESET_FILE.write_text(yaml.safe_dump(stored, sort_keys=True))


# --------------------------------------------------------------- live check
_TRANSLATION = re.compile(r'Translation:\s*\[\s*([-+0-9.eE]+),\s*([-+0-9.eE]+),\s*([-+0-9.eE]+)\s*\]')


def parse_tf_echo(lines):
    """Last translation printed by ``tf2_echo tool0 probe_tcp`` (m), or None."""
    found = None
    for line in lines:
        match = _TRANSLATION.search(line)
        if match:
            found = [float(v) for v in match.groups()]
    return found
