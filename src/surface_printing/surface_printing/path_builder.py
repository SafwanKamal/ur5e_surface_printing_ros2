"""Parametric, orientable current-pose paths. Pure Python; no ROS imports.

A path is designed in a local frame (millimetres) whose origin is the captured
nozzle tip, so the first waypoint always coincides with the tip (the planner
requires the robot to start there). Local axes:

    u  forward (the direction lead-ins, lines and raster rows travel)
    v  sideways
    w  build direction (tubes, helices and columns rise along +w)

The local frame is placed with a base plane (xy, xz or yz, as used by the
original planar generators) and then rotated by yaw/pitch/roll about the tip.
Nozzle orientation is never changed: every waypoint keeps the captured
quaternion, which the planner/executor already require at the start.

The GUI uses this module for its live preview and the ``make_custom_path``
executable uses the same code to write the world-meter CSV, so what the
operator previews is exactly what is captured.
"""
import math

from .column_tube_geometry import column_tube_path
from .demo_geometry import demo_offsets, repeat_offsets
from .lead_circle_geometry import lead_circle_offsets
from .lead_helix_geometry import lead_helix_points
from .tube_geometry import tube_points

MAX_POINTS = 100001
MAX_EXTENT_MM = 250.0

# Shape -> (parameter, default, low, high, integer?) in the order the GUI shows.
SHAPES = {
    'line': (('length', 10.0, 0.1, 250, False),),
    'rectangle': (('width', 10.0, 0.1, 250, False), ('depth', 5.0, 0.1, 250, False)),
    'square': (('width', 5.0, 0.1, 250, False),),
    'circle': (('diameter', 5.0, 0.1, 250, False),),
    'arc': (('diameter', 10.0, 0.1, 250, False), ('sweep_deg', 180.0, 1, 360, False)),
    'polygon': (('diameter', 10.0, 0.1, 250, False), ('sides', 6, 3, 64, True)),
    'spiral': (('inner_diameter', 2.0, 0.0, 250, False), ('outer_diameter', 10.0, 0.2, 250, False),
               ('pitch', 0.5, 0.05, 50, False)),
    'zigzag': (('width', 10.0, 0.1, 250, False), ('depth', 10.0, 0.1, 250, False),
               ('row_spacing', 0.5, 0.05, 50, False)),
    'tube': (('diameter', 10.0, 0.1, 100, False), ('height', 1.0, 0.01, 100, False),
             ('pitch', 0.5, 0.01, 100, False)),
    'lead_circle': (('lead_in', 10.0, 0, 100, False), ('inner_diameter', 2.0, 0.01, 100, False),
                    ('bead_width', 0.5, 0, 10, False)),
    'lead_helix': (('lead_in', 10.0, 0, 100, False), ('inner_diameter', 2.0, 0.01, 100, False),
                   ('bead_width', 0.5, 0, 10, False), ('height', 10.0, 0.01, 100, False),
                   ('pitch', 0.5, 0.01, 100, False)),
    'column_tube': (('lead_in', 10.0, 0, 100, False), ('inner_diameter', 10.0, 0.01, 100, False),
                    ('bead_width', 0.5, 0.01, 10, False), ('height', 3.0, 0.01, 100, False),
                    ('overlap', 0.2, 0, 0.99, False), ('column_count', 0, 0, 100000, True)),
    'waypoints': (),
}
# Shapes whose build direction leaves the print plane need a downward nozzle,
# like the original tube/helix/column generators.
THREE_D = ('tube', 'lead_helix', 'column_tube')
COMMON = (('spacing', 0.25, 0.01, 2, False), ('passes', 1, 1, 100, True))
LABELS = {
    'length': 'Length (mm)', 'width': 'Width (mm)', 'depth': 'Depth (mm)', 'diameter': 'Diameter (mm)',
    'sweep_deg': 'Sweep (degrees)', 'sides': 'Number of sides', 'inner_diameter': 'Inner diameter (mm)',
    'outer_diameter': 'Outer diameter (mm)', 'pitch': 'Pitch (mm)', 'row_spacing': 'Row spacing (mm)',
    'height': 'Height (mm)', 'lead_in': 'Lead-in (mm)', 'bead_width': 'Measured bead width (mm)',
    'overlap': 'Strand overlap fraction', 'column_count': 'Column count (0 = auto, even ≥4)',
    'spacing': 'Point spacing (mm)', 'passes': 'Passes',
}
HINTS = {
    'line': 'Straight segment along +u.',
    'rectangle': 'Closed rectangle; the tip is one corner.',
    'square': 'Closed square; the tip is one corner.',
    'circle': 'Circle starting at the tip; its centre is diameter/2 along +u.',
    'arc': 'Circular arc starting at the tip; centre is diameter/2 along +u.',
    'polygon': 'Regular polygon starting at a vertex at the tip.',
    'spiral': 'Planar Archimedean spiral from the inner to the outer diameter.',
    'zigzag': 'Serpentine raster fill: rows along +u, stepping along +v.',
    'tube': 'Helix rising along +w; centre is diameter/2 along −u (original tube).',
    'lead_circle': 'Lead-in along −u, then circle(s); path diameter = inner + bead width.',
    'lead_helix': 'Lead-in along −u, then a helix rising along +w.',
    'column_tube': 'Lead-in along −u, then alternating vertical strands around a tube wall.',
    'waypoints': 'Your own polyline: “u,v,w; u,v,w; …” in mm. The tip (0,0,0) is prepended.',
}
BASE_PLANES = {
    # columns are where local u, v, w land in world coordinates
    'xy': ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    'xz': ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
    'yz': ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
}


def defaults(shape):
    spec = {'shape': shape, 'plane': 'xy', 'direction': 1, 'yaw': 0.0, 'pitch_deg': 0.0, 'roll': 0.0,
            'waypoints': ''}
    for name, value, *_ in SHAPES[shape] + COMMON:
        spec[name] = value
    if shape in ('tube', 'lead_circle', 'lead_helix', 'column_tube'):
        spec['spacing'] = 0.25 if shape == 'tube' else 0.1
    if shape in ('lead_circle', 'lead_helix', 'column_tube'):
        spec['direction'] = 1
    return spec


def _value(spec, name, default, low, high, whole):
    raw = spec.get(name, default)
    try:
        value = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{LABELS.get(name, name)} must be a number') from exc
    if not math.isfinite(value) or value < low or value > high:
        raise ValueError(f'{LABELS.get(name, name)} must be between {low:g} and {high:g}')
    if whole:
        if not value.is_integer():
            raise ValueError(f'{LABELS.get(name, name)} must be a whole number')
        return int(value)
    return value


def parameters(spec):
    shape = spec.get('shape')
    if shape not in SHAPES:
        raise ValueError(f'Unknown shape {shape!r}')
    values = {name: _value(spec, name, default, low, high, whole)
              for name, default, low, high, whole in SHAPES[shape] + COMMON}
    for name, low, high in (('yaw', -360, 360), ('pitch_deg', -180, 180), ('roll', -180, 180)):
        values[name] = _value(spec, name, 0.0, low, high, False)
    values['direction'] = _value(spec, 'direction', 1, -1, 1, True)
    if values['direction'] == 0:
        raise ValueError('Direction must be -1 or +1')
    plane = spec.get('plane', 'xy')
    if plane not in BASE_PLANES:
        raise ValueError('Base plane must be xy, xz or yz')
    values['plane'] = plane
    values['shape'] = shape
    values['waypoints'] = spec.get('waypoints', '')
    return values


def _densify(points, spacing):
    out = [points[0]]
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        n = max(1, math.ceil(length / spacing - 1e-9))
        out.extend(tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3)) for i in range(1, n + 1))
    return out


def _arc(center_u, radius, start_angle, sweep, spacing, w=0.0):
    count = max(8, math.ceil(abs(sweep) * radius / spacing))
    return [(center_u + radius * math.cos(start_angle + sweep * i / count),
             radius * math.sin(start_angle + sweep * i / count), w) for i in range(count + 1)]


def _repeat(points, passes):
    if passes == 1:
        return points
    closed = math.dist(points[0], points[-1]) <= 1e-9
    result = list(points)
    for index in range(1, passes):
        traversal = points if closed or index % 2 == 0 else list(reversed(points))
        result.extend(traversal[1:])
    return result


def _parse_waypoints(text):
    points = [(0.0, 0.0, 0.0)]
    chunks = [c for c in str(text).replace('\n', ';').split(';') if c.strip()]
    if not chunks:
        raise ValueError('Enter at least one waypoint as “u,v,w” in mm (w is optional)')
    for chunk in chunks:
        try:
            values = [float(v) for v in chunk.replace(' ', ',').split(',') if v.strip()]
        except ValueError as exc:
            raise ValueError(f'Waypoint {chunk.strip()!r} is not numeric') from exc
        if len(values) == 2:
            values.append(0.0)
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise ValueError(f'Waypoint {chunk.strip()!r} needs 2 or 3 numbers')
        if math.dist(values, points[-1]) > 1e-9:
            points.append(tuple(values))
    if len(points) < 2:
        raise ValueError('Waypoints must leave the tip')
    return points


def local_path(spec):
    """Return (points, phases, info) in local millimetres; points[0] == (0,0,0)."""
    p = parameters(spec)
    shape, spacing, sign = p['shape'], p['spacing'], p['direction']
    phases = None
    info = {}
    if shape in ('line', 'square', 'circle'):
        size = p['length'] if shape == 'line' else p['width'] if shape == 'square' else p['diameter']
        if size > 100 or spacing < 0.1:
            # Original planar generator limits; larger sizes use the general builder below.
            pts = None
        else:
            pts = [(u * 1000 * sign, v * 1000 * sign, 0.0)
                   for u, v in repeat_offsets(demo_offsets(shape, size, spacing), p['passes'])]
        if pts is None:
            if shape == 'line':
                pts = _densify([(0, 0, 0), (size, 0, 0)], spacing)
            elif shape == 'square':
                pts = _densify([(0, 0, 0), (size, 0, 0), (size, size, 0), (0, size, 0), (0, 0, 0)], spacing)
            else:
                pts = _arc(size / 2, size / 2, math.pi, -2 * math.pi, spacing)
            pts = [(u * sign, v * sign, w) for u, v, w in _repeat(pts, p['passes'])]
    elif shape == 'rectangle':
        w_, d_ = p['width'], p['depth']
        pts = _densify([(0, 0, 0), (w_, 0, 0), (w_, d_, 0), (0, d_, 0), (0, 0, 0)], spacing)
    elif shape == 'arc':
        r = p['diameter'] / 2
        pts = _arc(r, r, math.pi, -math.radians(p['sweep_deg']), spacing)
    elif shape == 'polygon':
        r, n = p['diameter'] / 2, p['sides']
        corners = [(r - r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n), 0.0)
                   for i in range(n + 1)]
        corners[-1] = (0.0, 0.0, 0.0)
        pts = _densify(corners, spacing)
    elif shape == 'spiral':
        r0, r1, pitch = p['inner_diameter'] / 2, p['outer_diameter'] / 2, p['pitch']
        if r1 <= r0:
            raise ValueError('Outer diameter must exceed inner diameter')
        turns = (r1 - r0) / pitch
        total = 2 * math.pi * turns
        # Start on the inner circle; centre lies r0 along +u (or at the tip when r0 = 0).
        pts, theta = [], 0.0
        while theta < total:
            r = r0 + pitch * theta / (2 * math.pi)
            pts.append((r0 - r * math.cos(theta), r * math.sin(theta), 0.0))
            theta += max(1e-3, spacing / max(r, spacing))
        theta = total
        pts.append((r0 - r1 * math.cos(theta), r1 * math.sin(theta), 0.0))
        pts[0] = (0.0, 0.0, 0.0)
        info['turns'] = turns
    elif shape == 'zigzag':
        width, depth, row = p['width'], p['depth'], p['row_spacing']
        rows = int(math.floor(depth / row + 1e-9)) + 1
        corners = [(0.0, 0.0, 0.0)]
        for i in range(rows):
            v = i * row
            u_end = width if i % 2 == 0 else 0.0
            if i:
                corners.append((corners[-1][0], v, 0.0))
            corners.append((u_end, v, 0.0))
        pts = _densify(corners, spacing)
        info['rows'] = rows
    elif shape == 'tube':
        if p['pitch'] > p['height']:
            raise ValueError('Pitch cannot exceed height')
        pts = [(x * 1000, y * 1000, z * 1000)
               for x, y, z in tube_points((0., 0., 0.), p['diameter'], p['height'], p['pitch'], min(spacing, 1))]
    elif shape == 'lead_circle':
        if spacing < 0.1:
            raise ValueError('Lead-in circle point spacing must be at least 0.1 mm')
        pts = [(u * 1000, v * 1000, 0.0) for u, v in
               lead_circle_offsets(p['lead_in'], p['inner_diameter'], p['bead_width'], spacing, -1.0, p['passes'])]
    elif shape == 'lead_helix':
        if p['pitch'] > p['height']:
            raise ValueError('Pitch cannot exceed height')
        pts = [(x * 1000, y * 1000, z * 1000) for x, y, z in
               lead_helix_points((0., 0., 0.), p['lead_in'], p['inner_diameter'], p['bead_width'],
                                 p['height'], p['pitch'], min(spacing, 1))]
    elif shape == 'column_tube':
        records, meta = column_tube_path((0., 0., 0.), p['lead_in'], p['inner_diameter'], p['bead_width'],
                                         p['height'], p['overlap'], p['column_count'], min(spacing, 1))
        pts = [(x * 1000, y * 1000, z * 1000) for (x, y, z), _, _ in records]
        phases = [(phase, column) for _, phase, column in records]
        info.update(column_count=meta['column_count'], center_spacing_mm=meta['center_spacing_mm'])
    else:  # waypoints
        pts = _densify(_parse_waypoints(p['waypoints']), spacing)
    if shape in ('rectangle', 'arc', 'polygon', 'spiral', 'zigzag', 'waypoints'):
        pts = [(u * sign, v * sign, w) for u, v, w in _repeat(pts, p['passes'])]
    elif shape in ('tube', 'lead_helix', 'column_tube') and sign < 0:
        pts = [(-u, -v, w) for u, v, w in pts]
    elif shape == 'lead_circle' and sign < 0:
        pts = [(-u, -v, w) for u, v, w in pts]
    if len(pts) > MAX_POINTS:
        raise ValueError(f'Path has {len(pts)} points; increase spacing or reduce size/passes')
    pts[0] = (0.0, 0.0, 0.0)
    return pts, phases, info


def rotation(plane, yaw, pitch, roll):
    """3x3 matrix taking local (u, v, w) to world (x, y, z)."""
    base = [list(col) for col in BASE_PLANES[plane]]
    b = [[base[c][r] for c in range(3)] for r in range(3)]  # columns -> matrix
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]

    def mul(a, c):
        return [[sum(a[i][k] * c[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return mul(mul(mul(rz, ry), rx), b)


def build(spec):
    """World-aligned offsets (mm, relative to the tip) plus a summary."""
    p = parameters(spec)
    pts, phases, info = local_path(spec)
    m = rotation(p['plane'], p['yaw'], p['pitch_deg'], p['roll'])
    world = [tuple(sum(m[i][k] * q[k] for k in range(3)) for i in range(3)) for q in pts]
    world[0] = (0.0, 0.0, 0.0)
    lows = [min(q[i] for q in world) for i in range(3)]
    highs = [max(q[i] for q in world) for i in range(3)]
    extent = [h - lo for lo, h in zip(lows, highs)]
    if max(extent) > MAX_EXTENT_MM:
        raise ValueError(f'Path spans {max(extent):.1f} mm; the limit is {MAX_EXTENT_MM:g} mm')
    length = sum(math.dist(a, b) for a, b in zip(world, world[1:]))
    if length <= 0:
        raise ValueError('Path has no length')
    info.update(points=len(world), length_mm=length, extent_mm=extent, min_mm=lows, max_mm=highs,
                rises=max(q[2] for q in world) > 1e-6 or p['shape'] in THREE_D,
                needs_downward=p['shape'] in THREE_D or any(abs(q[2]) > 1e-6 for q in world))
    return world, phases, info


def world_points(spec, start_m):
    """Absolute world-meter points for a tip at ``start_m``."""
    offsets, phases, info = build(spec)
    points = [tuple(s + o / 1000.0 for s, o in zip(start_m, q)) for q in offsets]
    points[0] = tuple(start_m)
    return points, phases, info
