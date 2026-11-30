"""Printable calibration board (PDF, pure Python, no extra packages).

The board matches the Calibration tab: ``cells`` x ``cells`` squares of
``cell_in`` inches, columns A.. along +X (left to right), rows 1.. along +Y
(bottom to top), the workspace centre mark half a square left of the grid middle
(middle of column J on the row 10/11 line; see workspace.DEFAULT_MARK_OFFSET_IN), and a
small cross at the centre of every square where the needle should arrive.

Layouts:
  letter / a4  tiles the board over several pages at true scale; every tile is a
               whole number of squares so the pages butt together on grid lines.
  single       one sheet (board + 1 in margin) for a plotter / large-format printer.

  a4-max /     the largest centred window of the same board that fits ONE sheet with
  letter-max   whole squares (A4: 7 x 11 squares = 7 x 11 in, columns G-M, rows 5-15).
               Labels match the full board, so the GUI squares line up.

Print at 100 % ("Actual size"); never "Fit to page". Every page carries a 5-inch
scale bar to check this.
"""
import math
import zlib
from pathlib import Path

PT = 72.0  # points per inch
PAGES = {'letter': (8.5, 11.0), 'a4': (210 / 25.4, 297 / 25.4)}
LAYOUTS = ('letter', 'a4', 'single', 'a4-max', 'letter-max')
MIN_MARGIN_IN = 0.45  # keeps content clear of typical printer no-print borders
TIGHT_MARGIN_IN = 0.17  # *-max layouts: the smallest border most office printers can print to
LETTERS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'

_W = {'F1': [278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556,
             556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667,
             611, 778, 722, 278, 500, 667, 556, 833, 722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667,
             667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500,
             222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584],
      'F2': [278, 333, 474, 556, 556, 889, 722, 238, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556,
             556, 556, 556, 556, 556, 556, 556, 333, 333, 584, 584, 584, 611, 975, 722, 722, 722, 722, 667,
             611, 778, 722, 278, 556, 722, 611, 833, 722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667,
             667, 611, 333, 278, 333, 584, 556, 333, 556, 611, 556, 611, 556, 333, 611, 611, 278, 278, 556,
             278, 889, 611, 611, 611, 611, 389, 556, 333, 611, 556, 778, 556, 556, 500, 389, 280, 389, 584]}


def column_label(i):
    return LETTERS[i] if i < 26 else LETTERS[i // 26 - 1] + LETTERS[i % 26]


def text_width(text, size, font='F1'):
    return sum(_W[font][ord(c) - 32] if 32 <= ord(c) < 127 else 556 for c in text) * size / 1000.0


def _esc(text):
    text = text.encode('latin-1', 'replace').decode('latin-1')
    return text.replace('\\', '\\\\').replace('(', '\\(').replace(')', '\\)')


class Canvas:
    """Minimal PDF content-stream builder (units: points, y up)."""
    def __init__(self):
        self.ops = []

    def add(self, op):
        self.ops.append(op)

    def gray(self, level, stroke=False):
        self.add(f'{level:.3f} {"G" if stroke else "g"}')

    def width(self, w):
        self.add(f'{w:.3f} w')

    def rect(self, x, y, w, h, fill=False, stroke=True):
        self.add(f'{x:.3f} {y:.3f} {w:.3f} {h:.3f} re ' + ('B' if fill and stroke else 'f' if fill else 'S'))

    def line(self, x1, y1, x2, y2):
        self.add(f'{x1:.3f} {y1:.3f} m {x2:.3f} {y2:.3f} l S')

    def circle(self, x, y, r, fill=False):
        k = 0.5523 * r
        self.add(f'{x + r:.3f} {y:.3f} m '
                 f'{x + r:.3f} {y + k:.3f} {x + k:.3f} {y + r:.3f} {x:.3f} {y + r:.3f} c '
                 f'{x - k:.3f} {y + r:.3f} {x - r:.3f} {y + k:.3f} {x - r:.3f} {y:.3f} c '
                 f'{x - r:.3f} {y - k:.3f} {x - k:.3f} {y - r:.3f} {x:.3f} {y - r:.3f} c '
                 f'{x + k:.3f} {y - r:.3f} {x + r:.3f} {y - k:.3f} {x + r:.3f} {y:.3f} c ' + ('f' if fill else 'S'))

    def arrow(self, x1, y1, x2, y2, head=9.0):
        angle = math.atan2(y2 - y1, x2 - x1)
        bx, by = x2 - head * math.cos(angle), y2 - head * math.sin(angle)
        self.line(x1, y1, bx, by)
        nx, ny = -math.sin(angle) * head * 0.45, math.cos(angle) * head * 0.45
        self.add(f'{x2:.3f} {y2:.3f} m {bx + nx:.3f} {by + ny:.3f} l {bx - nx:.3f} {by - ny:.3f} l h f')

    def text(self, x, y, text, size=8, font='F1', align='left', angle=0):
        if align == 'center':
            dx = -text_width(text, size, font) / 2
        elif align == 'right':
            dx = -text_width(text, size, font)
        else:
            dx = 0.0
        if angle:
            c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            x, y = x + c * dx, y + s * dx
            self.add(f'BT /{font} {size:.2f} Tf {c:.4f} {s:.4f} {-s:.4f} {c:.4f} {x:.3f} {y:.3f} Tm '
                     f'({_esc(text)}) Tj ET')
        else:
            self.add(f'BT /{font} {size:.2f} Tf {x + dx:.3f} {y:.3f} Td ({_esc(text)}) Tj ET')

    def push(self):
        self.add('q')

    def pop(self):
        self.add('Q')

    def clip(self, x, y, w, h):
        self.add(f'{x:.3f} {y:.3f} {w:.3f} {h:.3f} re W n')

    def translate(self, dx, dy):
        self.add(f'1 0 0 1 {dx:.3f} {dy:.3f} cm')

    def data(self):
        return ('\n'.join(self.ops) + '\n').encode('latin-1')


def split(total, most):
    """Split ``total`` squares into the fewest near-equal whole tiles of at most ``most``."""
    if most < 1:
        raise ValueError('The page is too small for one square')
    count = math.ceil(total / most)
    base, extra = divmod(total, count)
    return [base + (1 if k < extra else 0) for k in range(count)]


def tiling(layout, cells, cell_in):
    """Page size (in) plus tile column/row counts (columns left->right, rows bottom->top)."""
    if layout == 'single':
        size = cells * cell_in + 2.0
        return (size, size), [cells], [cells]
    if layout.endswith('-max'):
        width, height = PAGES.get(layout[:-4], (None, None))
        if width is None:
            raise ValueError(f'Layout must be one of {", ".join(LAYOUTS)}')
        cols = min(cells, int((width - 2 * TIGHT_MARGIN_IN) // cell_in))
        rows = min(cells, int((height - 2 * TIGHT_MARGIN_IN) // cell_in))
        if cols < 1 or rows < 1:
            raise ValueError('The page is too small for one square')
        return (width, height), [cols], [rows]
    if layout not in PAGES:
        raise ValueError(f'Layout must be one of {", ".join(LAYOUTS)}')
    width, height = PAGES[layout]
    cols = split(cells, int((width - 2 * MIN_MARGIN_IN) // cell_in))
    rows = split(cells, int((height - 2 * MIN_MARGIN_IN) // cell_in))
    return (width, height), cols, rows


def draw_board(c, cells, cell, shade=0.82, mark=(-0.5, 0.0)):
    """Whole board in board coordinates (points, origin at the A1 outer corner)."""
    size = cells * cell
    c.gray(shade)
    for i in range(cells):
        for j in range(cells):
            if (i + j) % 2 == 0:
                c.rect(i * cell, j * cell, cell, cell, fill=True, stroke=False)
    c.gray(0, stroke=True)
    c.width(0.5)
    for k in range(cells + 1):
        c.line(k * cell, 0, k * cell, size)
        c.line(0, k * cell, size, k * cell)
    c.width(1.6)
    c.rect(0, 0, size, size)
    # Target crosses and cell names.
    arm = min(0.1 * cell, 4.0)
    label = max(4.0, min(7.0, cell * 0.11))
    c.width(0.45)
    c.gray(0)
    for i in range(cells):
        for j in range(cells):
            x, y = (i + 0.5) * cell, (j + 0.5) * cell
            c.line(x - arm, y, x + arm, y)
            c.line(x, y - arm, x, y + arm)
            c.text(i * cell + 2.2, j * cell + 2.4, f'{column_label(i)}{j + 1}', label)
    # Centre point and axes (``mark`` = offset of the centre from the grid middle, in squares).
    mid = size / 2
    mx, my = mid + mark[0] * cell, mid + mark[1] * cell
    _centre(c, mx, my, cell, mid)


def _centre(c, mx, my, cell, mid):
    """Centre cross, circle and +X/+Y arrows at (mx, my)."""
    c.width(1.2)
    c.circle(mx, my, min(0.3 * cell, 14))
    c.line(mx - 0.42 * cell, my, mx + 0.42 * cell, my)
    c.line(mx, my - 0.42 * cell, mx, my + 0.42 * cell)
    c.circle(mx, my, 1.3, fill=True)
    c.width(1.6)
    length = min(2.6 * cell, 2 * mid - mx - 0.4 * cell, 2 * mid - my - 0.4 * cell)
    c.arrow(mx + 0.6 * cell, my, mx + length, my, head=10)
    c.arrow(mx, my + 0.6 * cell, mx, my + length, head=10)
    c.text(mx + length + 3, my - 4, '+X', 11, 'F2')
    c.text(mx + 5, my + length - 2, '+Y', 11, 'F2')
    c.text(mx + 0.2 * cell, my - 0.36 * cell, 'CENTRE', 6.5, 'F2')


def edge_labels(c, cells, cell, sides, gap=5.0, size=9, columns=None, rows=None):
    total = cells * cell
    for i in columns if columns is not None else range(cells):
        x = (i + 0.5) * cell
        if 'bottom' in sides:
            c.text(x, -gap - size * 0.75, column_label(i), size, 'F2', 'center')
        if 'top' in sides:
            c.text(x, total + gap, column_label(i), size, 'F2', 'center')
    for j in rows if rows is not None else range(cells):
        y = (j + 0.5) * cell - size * 0.35
        if 'left' in sides:
            c.text(-gap, y, str(j + 1), size, 'F2', 'right')
        if 'right' in sides:
            c.text(total + gap, y, str(j + 1), size, 'F2', 'left')


def scale_bar(c, x, y, inches=5, vertical=False):
    """A ruler ``inches`` long with quarter-inch ticks (horizontal, or upwards when vertical)."""
    c.gray(0)
    c.gray(0, stroke=True)
    c.width(0.8)
    label = f'{inches} in ({inches * 25.4:g} mm) at 100 % scale'
    if vertical:
        c.line(x, y, x, y + inches * PT)
        for k in range(inches * 4 + 1):
            tall = 6 if k % 4 == 0 else 3
            c.line(x, y + k * PT / 4, x + tall, y + k * PT / 4)
        c.text(x + 15, y + inches * PT / 2, label, 6.5, align='center', angle=90)
        return
    c.line(x, y, x + inches * PT, y)
    for k in range(inches * 4 + 1):
        tall = 6 if k % 4 == 0 else 3
        c.line(x + k * PT / 4, y, x + k * PT / 4, y + tall)
    c.text(x + inches * PT + 4, y - 1, '= ' + label, 6.5)


def crop_marks(c, x, y, w, h, length=10.0, gap=2.0):
    c.width(0.4)
    c.gray(0, stroke=True)
    for cx, sx in ((x, -1), (x + w, 1)):
        for cy, sy in ((y, -1), (y + h, 1)):
            c.line(cx + sx * gap, cy, cx + sx * (gap + length), cy)
            c.line(cx, cy + sy * gap, cx, cy + sy * (gap + length))


def mini_map(c, x, y, cols, rows, here, box=7.0):
    c.width(0.5)
    for r in range(len(rows)):
        for k in range(len(cols)):
            c.gray(0.25 if (r, k) == here else 1.0)
            c.gray(0, stroke=True)
            c.rect(x + k * box, y + r * box, box, box, fill=True)
    c.gray(0)


def window(cells, count):
    """First index of ``count`` squares kept as close to the board centre as possible."""
    return (cells - count) // 2


def build_window(layout, cells, cell_in, title, mark=(-0.5, 0.0)):
    """One sheet: the largest whole-square window of the board around its centre."""
    (page_w, page_h), (ncols,), (nrows,) = tiling(layout, cells, cell_in)
    cell = cell_in * PT
    pw, ph = page_w * PT, page_h * PT
    i0, j0 = window(cells, ncols), window(cells, nrows)
    tw, th = ncols * cell, nrows * cell
    ox, oy = (pw - tw) / 2, (ph - th) / 2
    board_c = Canvas()
    draw_board(board_c, cells, cell, mark=mark)
    c = Canvas()
    c.push()
    c.clip(ox, oy, tw, th)
    c.translate(ox - i0 * cell, oy - j0 * cell)
    c.ops.extend(board_c.ops)
    c.pop()
    side, vertical = ox, oy  # free border widths (pt)
    c.gray(0)
    if vertical >= 10:
        for k in range(ncols):
            c.text(ox + (k + 0.5) * cell, oy - 8.5, column_label(i0 + k), 7, 'F2', 'center')
    if side >= 12:
        for k in range(nrows):
            c.text(ox - 3, oy + (k + 0.5) * cell - 2.5, str(j0 + k + 1), 7, 'F2', 'right')
    c.width(1.2)
    c.gray(0, stroke=True)
    c.rect(ox, oy, tw, th)
    span = (f'columns {column_label(i0)}-{column_label(i0 + ncols - 1)}, rows {j0 + 1}-{j0 + nrows} '
            f'of the {cells} x {cells} board ({ncols} x {nrows} squares of {cell_in:g} in)')
    if vertical >= 9:
        c.text(ox, oy + th + max(2.0, vertical - 9), f'{title}: {span}. Print at 100 % (Actual size).', 6, 'F2')
    if side >= 30 and th >= 5 * PT:
        scale_bar(c, ox + tw + 5, oy + (th - 5 * PT) / 2, vertical=True)
    return [((pw, ph), c.data())]


def build_pages(layout='letter', cells=20, cell_in=1.0, title='Workspace calibration board', mark=(-0.5, 0.0)):
    if layout.endswith('-max'):
        return build_window(layout, cells, cell_in, title, mark)
    (page_w, page_h), cols, rows = tiling(layout, cells, cell_in)
    cell = cell_in * PT
    pw, ph = page_w * PT, page_h * PT
    board_c = Canvas()
    draw_board(board_c, cells, cell, mark=mark)
    board_ops = board_c.ops
    pages = []
    size_text = f'{cells} x {cells} squares of {cell_in:g} in ({cells * cell_in:g} x {cells * cell_in:g} in)'
    count = len(cols) * len(rows)
    number = 0
    # Page order: top row of tiles first, left to right (reading order).
    for r in reversed(range(len(rows))):
        for k in range(len(cols)):
            number += 1
            c = Canvas()
            i0, j0 = sum(cols[:k]), sum(rows[:r])
            tw, th = cols[k] * cell, rows[r] * cell
            ox, oy = (pw - tw) / 2, (ph - th) / 2
            c.push()
            c.clip(ox, oy, tw, th)
            c.translate(ox - i0 * cell, oy - j0 * cell)
            c.ops.extend(board_ops)
            c.pop()
            sides = [s for s, edge in (('left', k == 0), ('right', k == len(cols) - 1),
                                       ('bottom', r == 0), ('top', r == len(rows) - 1)) if edge]
            c.push()
            c.translate(ox - i0 * cell, oy - j0 * cell)
            # Edge labels only for the columns/rows on this tile.
            sub = Canvas()
            edge_labels(sub, cells, cell, sides, size=8 if layout != 'single' else 11,
                        columns=range(i0, i0 + cols[k]), rows=range(j0, j0 + rows[r]))
            c.ops.extend(sub.ops)
            c.pop()
            top = ph - (ph - th) / 2
            if layout == 'single':
                c.text(ox, top + 34, title, 16, 'F2')
                c.text(ox, top + 20, size_text + '. The CENTRE mark = saved workspace centre point. '
                       'Align +X / +Y with the robot world axes (RViz).', 9)
                scale_bar(c, ox, oy - 40)
                c.text(ox, oy - 54, 'Print at 100 % (actual size). Check the scale bar and one full row '
                       f'({cells * cell_in:g} in) with a ruler before use.', 8)
            else:
                c.text(ox, top + 13, f'{title} - page {number} of {count}', 8, 'F2')
                c.text(ox + tw, top + 13, f'columns {column_label(i0)}-{column_label(i0 + cols[k] - 1)}, '
                       f'rows {j0 + 1}-{j0 + rows[r]}', 7, align='right')
                mini_map(c, pw - (pw - tw) / 2 + 6, top - 7 * len(rows), cols, rows, (r, k))
                crop_marks(c, ox, oy, tw, th)
                scale_bar(c, ox + tw + 22, oy + (th - 5 * PT) / 2, vertical=True)
                joins = [s for s in ('left', 'right', 'bottom', 'top') if s not in sides]
                note = ('Print at 100 % (Actual size, not Fit). Trim along the border on the ' +
                        ', '.join(joins) + ' side' + ('s' if len(joins) > 1 else '') +
                        ' and butt-join to the next page so the grid lines continue; tape on the back.')
                c.text(ox, max(oy - 24, 8), note, 5.5)
            pages.append(((pw, ph), c.data()))
    return pages


def write_pdf(filename, layout='letter', cells=20, cell_in=1.0, title='Workspace calibration board',
              mark_offset_in=(-0.5, 0.0)):
    mark = tuple(float(v) / cell_in for v in mark_offset_in)
    pages = build_pages(layout, cells, cell_in, title, mark)
    objects = {}
    page_ids = []
    next_id = 5
    for (pw, ph), content in pages:
        stream = zlib.compress(content, 9)
        content_id, page_id = next_id, next_id + 1
        next_id += 2
        objects[content_id] = (f'<< /Length {len(stream)} /Filter /FlateDecode >>\nstream\n'.encode()
                               + stream + b'\nendstream')
        objects[page_id] = (f'<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {pw:.3f} {ph:.3f}] '
                            f'/Resources << /Font << /F1 3 0 R /F2 4 0 R >> >> /Contents {content_id} 0 R >>'
                            ).encode()
        page_ids.append(page_id)
    objects[1] = b'<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>'
    objects[2] = (f'<< /Type /Pages /Kids [{" ".join(f"{p} 0 R" for p in page_ids)}] '
                  f'/Count {len(page_ids)} >>').encode()
    objects[3] = b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>'
    objects[4] = b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>'
    out = bytearray(b'%PDF-1.4\n%\xe2\xe3\xcf\xd3\n')
    offsets = {}
    for number in sorted(objects):
        offsets[number] = len(out)
        out += f'{number} 0 obj\n'.encode() + objects[number] + b'\nendobj\n'
    xref = len(out)
    total = max(objects) + 1
    out += f'xref\n0 {total}\n0000000000 65535 f \n'.encode()
    for number in range(1, total):
        out += f'{offsets[number]:010d} 00000 n \n'.encode()
    out += f'trailer\n<< /Size {total} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n'.encode()
    path = Path(filename).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(bytes(out))
    return path, len(pages)


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description='Write the printable workspace calibration board.')
    parser.add_argument('output', type=Path)
    parser.add_argument('--layout', choices=LAYOUTS, default='letter')
    parser.add_argument('--cells', type=int, default=20)
    parser.add_argument('--cell-in', type=float, default=1.0)
    args = parser.parse_args(argv)
    path, count = write_pdf(args.output, args.layout, args.cells, args.cell_in)
    print(f'Wrote {path} ({count} page{"s" if count != 1 else ""})')


if __name__ == '__main__':
    main()
