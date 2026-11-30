"""Measure the needle TCP by pivoting: touch one fixed point in several orientations.

For every captured flange pose (world -> tool0 rotation R_i, position p_i) the tip
satisfies  R_i t + p_i = c,  with t the tip in tool0 and c the fixed point in world.
Stacking all poses gives an over-determined linear system in (t, c) solved by least
squares (numpy-free, 6x6 normal equations). The residuals show how well the tip
stayed on the point.

Pivoting fixes the tip POSITION only. The needle DIRECTION is not observable from
touching a point, so it is measured separately (optional): point the needle straight
down (world -Z), capture once, and the needle axis in tool0 is R^T (0, 0, -1).
probe_tcp's +Z is the needle direction (the planners treat probe_tcp +Z pointing
down as a vertical needle).
"""
import copy
import math
import re

from . import tool_config as tc

MIN_POSES = 4
MIN_SPREAD_DEG = 30.0
GOOD_RMS_MM = 0.5
MAX_APPLY_RMS_MM = 1.5
MAX_CHANGE_MM = 50.0

_QUATERNION = re.compile(r'Quaternion[^\[]*\[\s*([-+0-9.eE]+),\s*([-+0-9.eE]+),\s*([-+0-9.eE]+),'
                         r'\s*([-+0-9.eE]+)\s*\]')


# ---------------------------------------------------------------- parsing
def parse_samples(lines):
    """Every complete (translation m, quaternion xyzw) sample printed by ``tf2_echo``."""
    translation = None
    samples = []
    for line in lines:
        match = tc._TRANSLATION.search(line)
        if match:
            translation = [float(v) for v in match.groups()]
            continue
        match = _QUATERNION.search(line)
        if match and translation is not None:
            samples.append((tuple(translation), normalise([float(v) for v in match.groups()])))
            translation = None
    return samples


def parse_pose(lines):
    """Last (translation m, quaternion xyzw) printed by ``tf2_echo``, or None."""
    samples = parse_samples(lines)
    return samples[-1] if samples else None


def steady(samples, mm=0.2, deg=0.1):
    """True when the last two samples agree: the tool was held still while reading."""
    if len(samples) < 2:
        return False
    (p1, q1), (p2, q2) = samples[-2:]
    return (math.dist(p1, p2) * 1000 <= mm and
            rotation_angle_deg(quat_matrix(q1), quat_matrix(q2)) <= deg)


def normalise(q):
    n = math.sqrt(sum(v * v for v in q))
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('Invalid quaternion')
    return tuple(v / n for v in q)


# ------------------------------------------------------------- rotations
def quat_matrix(q):
    x, y, z, w = normalise(q)
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def apply(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def rotation_angle_deg(a, b):
    """Angle of the relative rotation between two rotation matrices."""
    r = mat_mul(transpose(a), b)
    cos = max(-1.0, min(1.0, (r[0][0] + r[1][1] + r[2][2] - 1) / 2))
    return math.degrees(math.acos(cos))


def rpy_matrix(rpy):
    m = tc._matrix((0, 0, 0), rpy)
    return [row[:3] for row in m[:3]]


def matrix_rpy(m):
    """URDF roll-pitch-yaw (R = Rz(y) Ry(p) Rx(r)) of a rotation matrix."""
    pitch = math.asin(max(-1.0, min(1.0, -m[2][0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(m[2][1], m[2][2])
        yaw = math.atan2(m[1][0], m[0][0])
    else:  # gimbal lock: put everything in yaw
        roll = 0.0
        yaw = math.atan2(-m[0][1], m[1][1])
    return [roll, pitch, yaw]


def axis_angle(axis, angle):
    x, y, z = axis
    c, s, k = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k]]


def align(a, b):
    """Smallest rotation taking unit vector a onto unit vector b."""
    cross = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    s = math.sqrt(sum(v * v for v in cross))
    c = max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))
    if s < 1e-12:
        if c > 0:
            return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        raise ValueError('The measured needle direction is opposite to the configured one')
    return axis_angle([v / s for v in cross], math.atan2(s, c))


# ------------------------------------------------------------------ solve
def _solve(a, b):
    """Solve a square linear system by Gaussian elimination with partial pivoting."""
    n = len(a)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            raise ValueError('The poses do not determine the tip: rotate the needle more between captures')
        m[col], m[pivot] = m[pivot], m[col]
        for r in range(n):
            if r != col:
                f = m[r][col] / m[col][col]
                m[r] = [x - f * y for x, y in zip(m[r], m[col])]
    return [m[i][n] / m[i][i] for i in range(n)]


def spread_deg(poses):
    rotations = [quat_matrix(q) for _, q in poses]
    return max((rotation_angle_deg(a, b) for i, a in enumerate(rotations) for b in rotations[i + 1:]),
               default=0.0)


def solve_pivot(poses):
    """Tip in tool0 and fixed point in world (m) plus residuals (mm) from (p, q) poses."""
    if len(poses) < 3:
        raise ValueError('Capture at least 3 poses (4 or more recommended)')
    rows, rhs = [], []
    for p, q in poses:
        r = quat_matrix(q)
        for i in range(3):
            rows.append(r[i] + [-1.0 if j == i else 0.0 for j in range(3)])
            rhs.append(-p[i])
    ata = [[sum(row[i] * row[j] for row in rows) for j in range(6)] for i in range(6)]
    atb = [sum(row[i] * value for row, value in zip(rows, rhs)) for i in range(6)]
    x = _solve(ata, atb)
    tip, point = x[:3], x[3:]
    residuals = []
    for p, q in poses:
        world = [a + b for a, b in zip(apply(quat_matrix(q), tip), p)]
        residuals.append(math.dist(world, point) * 1000.0)
    rms = math.sqrt(sum(r * r for r in residuals) / len(residuals))
    return {'tip_tool0_m': tip, 'point_world_m': point, 'residuals_mm': residuals, 'rms_mm': rms,
            'max_mm': max(residuals), 'spread_deg': spread_deg(poses), 'poses': len(poses)}


def needle_axis_tool0(q_vertical):
    """Needle direction in tool0 when the needle was pointed straight down (world -Z)."""
    r = quat_matrix(q_vertical)
    return apply(transpose(r), [0.0, 0.0, -1.0])


# ----------------------------------------------------- tool file mapping
def _frames(config):
    flange = rpy_matrix(tc.FLANGE_TO_TOOL0_RPY)
    mount = tc._matrix(config.get('mount_xyz', (0, 0, 0)), config.get('mount_rpy', (0, 0, 0)))
    return flange, [row[:3] for row in mount[:3]], [mount[i][3] for i in range(3)]


def tcp_rotation_tool0(config, tcp_rpy=None):
    flange, mount_rot, _ = _frames(config)
    return mat_mul(mat_mul(transpose(flange), mount_rot), rpy_matrix(tcp_rpy or config.get('tcp_rpy', (0, 0, 0))))


def tool0_to_tcp_xyz(config, tip_tool0):
    """tcp_xyz (mount frame, as stored in printing_tool.yaml) for a tip given in tool0."""
    flange, mount_rot, mount_pos = _frames(config)
    in_flange = apply(flange, tip_tool0)
    return apply(transpose(mount_rot), [a - b for a, b in zip(in_flange, mount_pos)])


def proposal(config, result, axis_tool0=None):
    """What applying the measurement would write, and how far it moves the TCP."""
    current_tip = tc.tip_in_tool0(config)
    tip = result['tip_tool0_m']
    xyz = tool0_to_tcp_xyz(config, tip)
    rpy = [float(v) for v in config.get('tcp_rpy', (0, 0, 0))]
    out = {'tcp_xyz': xyz, 'tcp_rpy': rpy, 'tip_tool0_m': tip,
           'shift_mm': [(a - b) * 1000.0 for a, b in zip(tip, current_tip)],
           'flange_to_tip_mm': tip[2] * 1000.0, 'sideways_mm': math.hypot(tip[0], tip[1]) * 1000.0,
           'axis_change_deg': None}
    out['shift_total_mm'] = math.sqrt(sum(v * v for v in out['shift_mm']))
    if axis_tool0 is not None:
        current = tcp_rotation_tool0(config)
        z = [row[2] for row in current]
        n = math.sqrt(sum(v * v for v in axis_tool0))
        axis = [v / n for v in axis_tool0]
        out['axis_change_deg'] = math.degrees(math.acos(max(-1.0, min(1.0, sum(a * b for a, b in zip(z, axis))))))
        new_tool0 = mat_mul(align(z, axis), current)
        flange, mount_rot, _ = _frames(config)
        out['tcp_rpy_with_axis'] = matrix_rpy(mat_mul(mat_mul(transpose(mount_rot), flange), new_tool0))
    return out


def quality(result):
    """(ok_to_apply, list of problems) for a pivot result."""
    problems = []
    if result['poses'] < MIN_POSES:
        problems.append(f'Capture at least {MIN_POSES} poses ({result["poses"]} so far)')
    if result['spread_deg'] < MIN_SPREAD_DEG:
        problems.append(f'Tilt the needle more between poses: largest difference {result["spread_deg"]:.0f}° '
                        f'(need ≥ {MIN_SPREAD_DEG:g}°)')
    if result['rms_mm'] > MAX_APPLY_RMS_MM:
        problems.append(f'Residual {result["rms_mm"]:.2f} mm RMS is too large (≤ {MAX_APPLY_RMS_MM:g} mm): '
                        'the tip moved off the point in some poses. Remove bad poses or start again.')
    return not problems, problems


def apply_measured(workspace, prop, use_axis=False):
    """Write the measured TCP (calibrated: false, backup kept). Returns the backup path."""
    if prop['shift_total_mm'] > MAX_CHANGE_MM:
        raise ValueError(f'The measured tip is {prop["shift_total_mm"]:.1f} mm from the configured one '
                         f'(limit {MAX_CHANGE_MM:g} mm). Check the needle and the captures before applying.')
    if use_axis and prop.get('tcp_rpy_with_axis') is None:
        raise ValueError('Capture the needle-vertical pose first')
    filename = tc.tool_path(workspace)
    config = tc.load(workspace)
    backup = tc._backup(filename)
    updated = copy.deepcopy(config)
    updated['tcp_xyz'] = [float(v) for v in prop['tcp_xyz']]
    if use_axis:
        updated['tcp_rpy'] = [float(v) for v in prop['tcp_rpy_with_axis']]
    updated['calibrated'] = False
    tc._write(filename, updated)
    return backup
