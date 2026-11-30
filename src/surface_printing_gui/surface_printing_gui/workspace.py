"""Workspace calibration geometry: a square board of square cells around a saved centre.

The board frame has its origin at the saved centre point (the tip position the
operator saved), +X along the board's column direction (A -> T) and +Y along the
row direction (1 -> 20). It may be turned about world Z by ``yaw_deg`` so the paper
does not need to be perfectly square to the robot. Cells are addressed like a
chessboard: column letter + row number, A1 at the board's -X/-Y corner.

Pure Python (no ROS) so the GUI, the printable board and the tests share it.
"""
import json
import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

INCH_M = 0.0254
DEFAULT_CELLS = 20
DEFAULT_CELL_IN = 1.0
# Where the centre mark (the saved centre point) sits relative to the middle of the
# square grid, in inches (+X right, +Y up on the board). -0.5 puts it half a square
# left of the grid middle: at the middle of column J's bottom/top edge between rows
# 10 and 11, so single-sheet windows are symmetric left/right.
DEFAULT_MARK_OFFSET_IN = (-0.5, 0.0)
MAX_HEIGHT_MM = 50.0
MAX_CLEARANCE_MM = 100.0
MAX_PLANE_TILT_DEG = 5.0      # a paper on a table; more means a bad touch point
MIN_PLANE_SPAN_MM = 100.0     # touch points must spread this far in two directions
MAX_PLANE_RMS_MM = 1.0        # flatness/touch consistency allowed for the fit
LETTERS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'


def store_dir():
    return Path.home() / '.local/share/surface_printing_gui'


def store_path(mode):
    if mode not in ('mock', 'physical'):
        raise ValueError('Mode must be mock or physical')
    return store_dir() / f'workspace_{mode}.json'


def column_label(i):
    return LETTERS[i] if i < 26 else LETTERS[i // 26 - 1] + LETTERS[i % 26]


def row_label(j):
    return str(j + 1)


@dataclass
class Board:
    centre_m: tuple
    yaw_deg: float = 0.0
    cells: int = DEFAULT_CELLS
    cell_in: float = DEFAULT_CELL_IN
    saved_at: float = field(default_factory=time.time)
    tool_print: str = ''
    note: str = ''
    mark_offset_in: tuple = DEFAULT_MARK_OFFSET_IN
    # Working plane z = z0 + gx (x - cx) + gy (y - cy) in world metres, (cx, cy) = centre;
    # None means the board is level at the centre height.
    plane: tuple = None
    plane_tool_print: str = ''
    plane_points: list = field(default_factory=list)

    def __post_init__(self):
        centre = tuple(float(v) for v in self.centre_m)
        if len(centre) != 3 or not all(math.isfinite(v) for v in centre):
            raise ValueError('The centre point must be three finite numbers (metres)')
        self.centre_m = centre
        self.yaw_deg = float(self.yaw_deg)
        if not math.isfinite(self.yaw_deg) or abs(self.yaw_deg) > 180:
            raise ValueError('Board rotation must be between -180 and 180 degrees')
        if int(self.cells) != self.cells or not 2 <= self.cells <= 40:
            raise ValueError('The board must have 2 to 40 cells per side')
        self.cells = int(self.cells)
        if not 0.1 <= float(self.cell_in) <= 4:
            raise ValueError('Cell size must be between 0.1 and 4 inches')
        self.cell_in = float(self.cell_in)
        offset = tuple(float(v) for v in self.mark_offset_in)
        if len(offset) != 2 or not all(math.isfinite(v) and abs(v) <= self.cells * self.cell_in / 2
                                       for v in offset):
            raise ValueError('The centre mark offset must be two numbers inside the board (inches)')
        self.mark_offset_in = offset
        if self.plane is not None:
            plane = tuple(float(v) for v in self.plane)
            if len(plane) != 3 or not all(math.isfinite(v) for v in plane):
                raise ValueError('The working plane must be three finite numbers')
            if math.degrees(math.atan(math.hypot(plane[0], plane[1]))) > MAX_PLANE_TILT_DEG:
                raise ValueError(f'The working plane is tilted more than {MAX_PLANE_TILT_DEG:g}°')
            self.plane = plane
        self.plane_points = [tuple(float(v) for v in point) for point in self.plane_points]

    # ------------------------------------------------------------ dimensions
    @property
    def cell_m(self):
        return self.cell_in * INCH_M

    @property
    def size_m(self):
        return self.cells * self.cell_m

    @property
    def half_m(self):
        return self.size_m / 2

    @property
    def grid_origin_local(self):
        """Board-frame (u, v) of the grid's -X/-Y (A1) outer corner; the centre mark is (0, 0)."""
        return (-self.half_m - self.mark_offset_in[0] * INCH_M, -self.half_m - self.mark_offset_in[1] * INCH_M)

    # ----------------------------------------------------------- addressing
    def name(self, i, j):
        self.check_cell(i, j)
        return column_label(i) + row_label(j)

    def check_cell(self, i, j):
        if not (0 <= i < self.cells and 0 <= j < self.cells):
            raise ValueError(f'Cell ({i}, {j}) is outside the {self.cells}x{self.cells} board')

    def parse(self, text):
        """'C7' -> (2, 6)."""
        text = str(text).strip().upper()
        letters = ''.join(ch for ch in text if ch.isalpha())
        digits = text[len(letters):]
        if not letters or not digits.isdigit():
            raise ValueError(f'{text!r} is not a cell name like C7')
        i = next((k for k in range(self.cells) if column_label(k) == letters), None)
        j = int(digits) - 1
        if i is None or not 0 <= j < self.cells:
            raise ValueError(f'{text} is not on this board (A1 to {self.name(self.cells - 1, self.cells - 1)})')
        return i, j

    def cell_centre_local(self, i, j):
        """Board-frame (u, v) metres of a cell centre."""
        self.check_cell(i, j)
        u0, v0 = self.grid_origin_local
        return (u0 + (i + 0.5) * self.cell_m, v0 + (j + 0.5) * self.cell_m)

    def cell_at_local(self, u, v):
        u0, v0 = self.grid_origin_local
        i = math.floor((u - u0) / self.cell_m)
        j = math.floor((v - v0) / self.cell_m)
        return (i, j) if 0 <= i < self.cells and 0 <= j < self.cells else None

    # ---------------------------------------------------------- transforms
    def to_world(self, u, v, height_m=0.0):
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        x0, y0, z0 = self.centre_m
        return (x0 + c * u - s * v, y0 + s * u + c * v, z0 + height_m)

    def to_local(self, x, y, z=None):
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        dx, dy = x - self.centre_m[0], y - self.centre_m[1]
        local = (c * dx + s * dy, -s * dx + c * dy)
        return local if z is None else local + (z - self.centre_m[2],)

    def direction_world(self, du, dv):
        """A board-frame step (du, dv) expressed in world X/Y."""
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        return (c * du - s * dv, s * du + c * dv)

    # ------------------------------------------------------- working plane
    def plane_active(self, tool_print=None):
        """The measured plane applies only to the needle it was measured with."""
        return self.plane is not None and (tool_print is None or self.plane_tool_print == tool_print)

    def surface_z(self, x, y, tool_print=None):
        """Paper height (world m) under (x, y): the measured plane, or the centre height."""
        if not self.plane_active(tool_print):
            return self.centre_m[2]
        gx, gy, z0 = self.plane
        return z0 + gx * (x - self.centre_m[0]) + gy * (y - self.centre_m[1])

    def plane_summary(self):
        """Tilt (deg) and the height range over the board corners (mm), or None."""
        if self.plane is None:
            return None
        gx, gy, z0 = self.plane
        corners = [self.surface_z(x, y) for x, y, _ in self.corners_world()]
        return {'tilt_deg': math.degrees(math.atan(math.hypot(gx, gy))),
                'corner_range_mm': (max(corners) - min(corners)) * 1000.0,
                'centre_offset_mm': (z0 - self.centre_m[2]) * 1000.0}

    def cell_target(self, i, j, height_mm=0.0, tool_print=None):
        """World target (m) ``height_mm`` above the paper at the centre of cell (i, j)."""
        height_mm = checked(height_mm, 'Height above the board (mm)', 0, MAX_HEIGHT_MM)
        u, v = self.cell_centre_local(i, j)
        x, y, _ = self.to_world(u, v)
        return (x, y, self.surface_z(x, y, tool_print) + height_mm / 1000.0)

    def centre_target(self, height_mm=0.0, tool_print=None):
        height_mm = checked(height_mm, 'Height above the board (mm)', 0, MAX_HEIGHT_MM)
        x, y, _ = self.centre_m
        return (x, y, self.surface_z(x, y, tool_print) + height_mm / 1000.0)

    def on_board(self, x, y, margin_m=1e-6):
        u, v = self.to_local(x, y)
        u0, v0 = self.grid_origin_local
        return (u0 - margin_m <= u <= u0 + self.size_m + margin_m and
                v0 - margin_m <= v <= v0 + self.size_m + margin_m)

    def corners_world(self):
        u0, v0 = self.grid_origin_local
        s = self.size_m
        return [self.to_world(u, v) for u, v in ((u0, v0), (u0 + s, v0), (u0 + s, v0 + s), (u0, v0 + s))]

    # --------------------------------------------------------- persistence
    def to_json(self):
        data = asdict(self)
        data['centre_m'] = list(self.centre_m)
        data['mark_offset_in'] = list(self.mark_offset_in)
        data['plane'] = None if self.plane is None else list(self.plane)
        data['plane_points'] = [list(p) for p in self.plane_points]
        data['size_in'] = self.cells * self.cell_in
        return data

    @classmethod
    def from_json(cls, data):
        keys = ('centre_m', 'yaw_deg', 'cells', 'cell_in', 'saved_at', 'tool_print', 'note', 'mark_offset_in',
                'plane', 'plane_tool_print', 'plane_points')
        return cls(**{k: data[k] for k in keys if k in data})


def checked(value, name, low, high):
    try:
        value = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be a number') from exc
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name} must be between {low:g} and {high:g}')
    return value


def fit_plane(points, centre_xy):
    """Least-squares plane z = z0 + gx (x - cx) + gy (y - cy) through touched points (world m).

    Returns gx, gy, z0, tilt, residuals (mm, signed: point above the plane > 0) and
    the smaller in-plane spread of the points (mm), which must be large enough to
    pin the tilt down. Three points fit exactly; four or more also measure flatness.
    """
    if len(points) < 3:
        raise ValueError('Touch at least 3 points (the 4 board corners are best)')
    cx, cy = centre_xy
    rows = [(1.0, x - cx, y - cy) for x, y, _ in points]
    zs = [z for _, _, z in points]
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    atb = [sum(r[i] * z for r, z in zip(rows, zs)) for i in range(3)]
    # Spread: smallest eigenvalue of the 2x2 xy covariance.
    n = len(points)
    mx, my = sum(r[1] for r in rows) / n, sum(r[2] for r in rows) / n
    sxx = sum((r[1] - mx) ** 2 for r in rows) / n
    syy = sum((r[2] - my) ** 2 for r in rows) / n
    sxy = sum((r[1] - mx) * (r[2] - my) for r in rows) / n
    smallest = (sxx + syy) / 2 - math.sqrt(((sxx - syy) / 2) ** 2 + sxy ** 2)
    span_mm = 2 * math.sqrt(max(smallest, 0.0)) * 1000.0
    if span_mm < MIN_PLANE_SPAN_MM:
        raise ValueError(f'The touch points are too close together or in a line (spread {span_mm:.0f} mm, '
                         f'need ≥ {MIN_PLANE_SPAN_MM:g} mm). Use points near the corners of the paper.')
    z0, gx, gy = _solve3(ata, atb)
    residuals = [(z - (z0 + gx * (x - cx) + gy * (y - cy))) * 1000.0 for x, y, z in points]
    return {'plane': (gx, gy, z0), 'tilt_deg': math.degrees(math.atan(math.hypot(gx, gy))),
            'residuals_mm': residuals, 'rms_mm': math.sqrt(sum(r * r for r in residuals) / n),
            'span_mm': span_mm, 'points': n}


def plane_problems(fit):
    problems = []
    if fit['tilt_deg'] > MAX_PLANE_TILT_DEG:
        problems.append(f'The plane is tilted {fit["tilt_deg"]:.2f}° (limit {MAX_PLANE_TILT_DEG:g}°): check the '
                        'touch points and that the tip really touched the paper each time')
    if fit['rms_mm'] > MAX_PLANE_RMS_MM:
        problems.append(f'The points are {fit["rms_mm"]:.2f} mm RMS off a flat plane (limit '
                        f'{MAX_PLANE_RMS_MM:g} mm): the paper is not flat or a touch was too hard/light')
    return problems


def _solve3(a, b):
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-15:
            raise ValueError('The touch points do not define a plane')
        m[col], m[pivot] = m[pivot], m[col]
        for r in range(3):
            if r != col:
                f = m[r][col] / m[col][col]
                m[r] = [x - f * y for x, y in zip(m[r], m[col])]
    return [m[i][3] / m[i][i] for i in range(3)]


def yaw_from_points(centre_m, axis_point_m, minimum_mm=20.0):
    """Board rotation (deg) from the centre and a point jogged along the board's +X axis."""
    dx, dy = axis_point_m[0] - centre_m[0], axis_point_m[1] - centre_m[1]
    if math.hypot(dx, dy) * 1000 < minimum_mm:
        raise ValueError(f'Move the tip at least {minimum_mm:g} mm along the board +X axis from the centre '
                         'before saving the axis point')
    return math.degrees(math.atan2(dy, dx))


def save(board, mode):
    target = store_path(mode)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(board.to_json(), indent=2))
    temporary.replace(target)
    return target


def load(mode):
    target = store_path(mode)
    if not target.is_file():
        return None
    try:
        return Board.from_json(json.loads(target.read_text()))
    except (ValueError, TypeError, KeyError, json.JSONDecodeError):
        return None


def move_spec(target_m, clearance_mm, spacing_mm=1.0):
    """Path spec for make_custom_path: lift, travel and descend to ``target_m``.

    The needle keeps its captured orientation; nothing is extruded (execution
    always runs with extrude false from the Calibration tab).
    """
    return {'shape': 'waypoints', 'target_world_m': [float(v) for v in target_m],
            'clearance_mm': checked(clearance_mm, 'Travel clearance (mm)', 0, MAX_CLEARANCE_MM),
            'spacing': checked(spacing_mm, 'Point spacing (mm)', 0.1, 2), 'extent_limit_mm': 800.0,
            'needle_mode': 'captured', 'purpose': 'workspace calibration move'}


def jog_spec(dx_mm, dy_mm, dz_mm, spacing_mm=0.5):
    """Path spec for a small straight relative jog in world millimetres."""
    step = tuple(checked(v, 'Jog step (mm)', -100, 100) for v in (dx_mm, dy_mm, dz_mm))
    if math.hypot(*step) < 0.01:
        raise ValueError('The jog step is zero')
    return {'shape': 'waypoints', 'plane': 'xy', 'yaw': 0, 'pitch_deg': 0, 'roll': 0, 'direction': 1,
            'passes': 1, 'spacing': checked(spacing_mm, 'Point spacing (mm)', 0.1, 2),
            'waypoints': ','.join(f'{v:.4f}' for v in step), 'needle_mode': 'captured',
            'purpose': 'workspace calibration jog'}


def arrival_error(target_m, actual_m, board=None):
    """Error report (mm): total, horizontal and vertical, plus board-frame components."""
    d = [(a - t) * 1000 for t, a in zip(target_m, actual_m)]
    report = {'total_mm': math.sqrt(sum(c * c for c in d)), 'horizontal_mm': math.hypot(d[0], d[1]),
              'vertical_mm': d[2], 'world_mm': d}
    if board is not None:
        c, s = math.cos(math.radians(board.yaw_deg)), math.sin(math.radians(board.yaw_deg))
        report['board_mm'] = (c * d[0] + s * d[1], -s * d[0] + c * d[1])
    return report
