"""Workspace calibration: board geometry, move paths and the printable board. No ROS required."""
import math
import re
from pathlib import Path
import sys
import tempfile
import unittest
import zlib
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing_gui'))
sys.path.insert(0, str(ROOT / 'src/surface_printing'))
from surface_printing import path_builder as pb  # noqa: E402
from surface_printing_gui import board_pdf  # noqa: E402
from surface_printing_gui import workspace as ws  # noqa: E402

INCH = 0.0254


class BoardGeometry(unittest.TestCase):
    def setUp(self):
        self.board = ws.Board((0.5, 0.1, 0.2))

    def test_default_board_is_20_by_20_inches(self):
        self.assertEqual(self.board.cells, 20)
        self.assertAlmostEqual(self.board.size_m, 20 * INCH)
        corners = self.board.corners_world()
        # The centre mark sits half a square left of the grid middle.
        self.assertAlmostEqual(corners[0][0], 0.5 - 9.5 * INCH)
        self.assertAlmostEqual(corners[2][0], 0.5 + 10.5 * INCH)
        self.assertAlmostEqual(corners[0][1], 0.1 - 10 * INCH)
        self.assertAlmostEqual(corners[2][1], 0.1 + 10 * INCH)
        symmetric = ws.Board((0.5, 0.1, 0.2), mark_offset_in=(0, 0))
        self.assertAlmostEqual(symmetric.corners_world()[0][0], 0.5 - 10 * INCH)

    def test_cell_names_and_centres(self):
        b = self.board
        self.assertEqual(b.name(0, 0), 'A1')
        self.assertEqual(b.name(19, 19), 'T20')
        self.assertEqual(b.parse('k10'), (10, 9))
        self.assertEqual(b.parse(' C7 '), (2, 6))
        for bad in ('U1', 'A21', 'A0', '7C', ''):
            with self.assertRaises(ValueError):
                b.parse(bad)
        # The centre mark is on the middle of column J, on the line between rows 10 and 11.
        u, v = b.cell_centre_local(9, 10)   # J11
        self.assertAlmostEqual(u, 0.0)
        self.assertAlmostEqual(v, 0.5 * INCH)
        u, v = b.cell_centre_local(9, 9)    # J10
        self.assertAlmostEqual(u, 0.0)
        self.assertAlmostEqual(v, -0.5 * INCH)
        u, v = b.cell_centre_local(0, 0)
        self.assertAlmostEqual(u, -9.0 * INCH)
        self.assertAlmostEqual(v, -9.5 * INCH)
        self.assertEqual(b.cell_at_local(u, v), (0, 0))
        self.assertEqual(b.cell_at_local(0.0, 0.01 * INCH), (9, 10))
        self.assertIsNone(b.cell_at_local(10.51 * INCH, 0))
        self.assertIsNone(b.cell_at_local(-9.51 * INCH, 0))

    def test_targets_world_with_height(self):
        x, y, z = self.board.cell_target(19, 0, height_mm=2)
        self.assertAlmostEqual(x, 0.5 + 10.0 * INCH)
        self.assertAlmostEqual(y, 0.1 - 9.5 * INCH)
        self.assertAlmostEqual(z, 0.202)
        self.assertEqual(self.board.centre_target(0), (0.5, 0.1, 0.2))
        with self.assertRaises(ValueError):
            self.board.cell_target(0, 0, height_mm=-1)
        with self.assertRaises(ValueError):
            self.board.cell_target(20, 0)

    def test_rotation_round_trip_and_axis_point(self):
        b = ws.Board((0.4, -0.2, 0.3), yaw_deg=30)
        x, y, _ = b.to_world(0.1, 0.0)
        self.assertAlmostEqual(x, 0.4 + 0.1 * math.cos(math.radians(30)))
        self.assertAlmostEqual(y, -0.2 + 0.1 * math.sin(math.radians(30)))
        u, v = b.to_local(x, y)
        self.assertAlmostEqual(u, 0.1)
        self.assertAlmostEqual(v, 0.0)
        self.assertAlmostEqual(ws.yaw_from_points((0, 0, 0), (0.1, 0.1, 0.0)), 45.0)
        with self.assertRaises(ValueError):
            ws.yaw_from_points((0, 0, 0), (0.005, 0, 0))
        dx, dy = b.direction_world(0, 1)
        self.assertAlmostEqual(dx, -0.5)

    def test_persistence_per_mode(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(ws, 'store_dir', lambda: Path(folder)):
            self.assertIsNone(ws.load('mock'))
            ws.save(ws.Board((1, 2, 3), yaw_deg=5, tool_print='abc'), 'mock')
            loaded = ws.load('mock')
            self.assertEqual(loaded.centre_m, (1.0, 2.0, 3.0))
            self.assertEqual(loaded.yaw_deg, 5.0)
            self.assertEqual(loaded.tool_print, 'abc')
            self.assertEqual(loaded.mark_offset_in, (-0.5, 0.0))
            self.assertIsNone(ws.load('physical'))
            (Path(folder) / 'workspace_physical.json').write_text('{broken')
            self.assertIsNone(ws.load('physical'))
        with self.assertRaises(ValueError):
            ws.store_path('other')

    def test_invalid_boards(self):
        for kwargs in ({'centre_m': (0, 0)}, {'centre_m': (0, 0, math.nan)},
                       {'centre_m': (0, 0, 0), 'cells': 1}, {'centre_m': (0, 0, 0), 'yaw_deg': 200}):
            with self.assertRaises(ValueError):
                ws.Board(**kwargs)

    def test_arrival_error_in_board_frame(self):
        b = ws.Board((0, 0, 0), yaw_deg=90)
        report = ws.arrival_error((0, 0, 0), (0.0, 0.001, 0.0005), b)
        self.assertAlmostEqual(report['horizontal_mm'], 1.0)
        self.assertAlmostEqual(report['board_mm'][0], 1.0)  # world +Y is board +X at 90 degrees
        self.assertAlmostEqual(report['vertical_mm'], 0.5)


class MovePaths(unittest.TestCase):
    def test_goto_lifts_travels_and_descends(self):
        start = (0.5, 0.1, 0.25)
        target = ws.Board((0.5, 0.1, 0.2)).cell_target(19, 19, 2)
        spec = pb.resolve_goto(ws.move_spec(target, 10), start)
        points, _, info = pb.world_points(spec, start)
        self.assertEqual(points[0], start)
        for a, b in zip(points[-1], target):
            self.assertAlmostEqual(a, b, places=9)
        top = max(p[2] for p in points)
        self.assertAlmostEqual(top, 0.26)  # 10 mm above the higher of start and target
        # Horizontal travel happens only at the top.
        for a, b in zip(points, points[1:]):
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-9:
                self.assertAlmostEqual(a[2], top)
                self.assertAlmostEqual(b[2], top)
        self.assertTrue(info['needs_downward'])

    def test_corner_to_corner_fits_the_extended_limit(self):
        b = ws.Board((0.5, 0.0, 0.2))
        start = b.cell_target(0, 0)
        spec = pb.resolve_goto(ws.move_spec(b.cell_target(19, 19), 5), start)
        _, _, info = pb.build(spec)
        self.assertAlmostEqual(max(info['extent_mm']), 19 * 25.4, places=6)
        # Ordinary designs keep the 250 mm limit.
        with self.assertRaises(ValueError):
            pb.build(dict(spec, extent_limit_mm=250))
        with self.assertRaises(ValueError):
            pb.build(dict(spec, extent_limit_mm=900))

    def test_goto_validation(self):
        with self.assertRaises(ValueError):
            pb.resolve_goto({'target_world_m': [0, 0], 'clearance_mm': 1}, (0, 0, 0))
        with self.assertRaises(ValueError):
            pb.resolve_goto({'target_world_m': [0, 0, 0], 'clearance_mm': 500}, (0, 0, 0))
        with self.assertRaises(ValueError):
            pb.resolve_goto({'target_world_m': [0, 0, 0], 'clearance_mm': 0}, (0, 0, 0))
        # Same height with no clearance is a straight line.
        spec = pb.resolve_goto({'target_world_m': [0.01, 0, 0], 'clearance_mm': 0}, (0, 0, 0))
        self.assertEqual(spec['waypoints'], '10.0000,0.0000,0.0000')

    def test_jog_spec(self):
        spec = ws.jog_spec(1, -2, 0)
        points, _, _ = pb.world_points(spec, (0.1, 0.2, 0.3))
        self.assertAlmostEqual(points[-1][0], 0.101)
        self.assertAlmostEqual(points[-1][1], 0.198)
        with self.assertRaises(ValueError):
            ws.jog_spec(0, 0, 0)
        with self.assertRaises(ValueError):
            ws.jog_spec(101, 0, 0)


def page_streams(data):
    streams = re.findall(rb'stream\n(.*?)\nendstream', data, re.S)
    return [zlib.decompress(s).decode('latin-1') for s in streams]


class PrintableBoard(unittest.TestCase):
    def test_tiling_uses_whole_squares_and_fits_the_page(self):
        for layout in ('letter', 'a4'):
            (w, h), cols, rows = board_pdf.tiling(layout, 20, 1.0)
            self.assertEqual(sum(cols), 20)
            self.assertEqual(sum(rows), 20)
            self.assertEqual(len(cols) * len(rows), 6)
            self.assertLessEqual(max(cols) + 2 * board_pdf.MIN_MARGIN_IN, w)
            self.assertLessEqual(max(rows) + 2 * board_pdf.MIN_MARGIN_IN, h)
        self.assertEqual(board_pdf.tiling('single', 20, 1.0), ((22.0, 22.0), [20], [20]))
        self.assertEqual(board_pdf.split(20, 7), [7, 7, 6])

    def test_pdf_is_true_scale_and_complete(self):
        with tempfile.TemporaryDirectory() as folder:
            for layout, pages in (('letter', 6), ('a4', 6), ('single', 1)):
                path, count = board_pdf.write_pdf(Path(folder) / f'b_{layout}.pdf', layout)
                self.assertEqual(count, pages)
                data = path.read_bytes()
                self.assertTrue(data.startswith(b'%PDF-1.4'))
                self.assertIn(b'/PrintScaling /None', data)
                self.assertEqual(len(re.findall(rb'/Type /Page ', data)), pages)
                streams = page_streams(data)
                # Every page carries the full board, clipped to its tile: one inch = 72 pt squares.
                self.assertIn('0.000 0.000 1440.000 1440.000 re S', streams[0])
                self.assertIn('72.000 72.000 72.000 72.000 re f', streams[0])  # B2 shaded like A1
                labels = ''.join(streams)
                self.assertIn('(A1) Tj', labels)
                self.assertIn('(T20) Tj', labels)
                self.assertIn('(+X) Tj', labels)
                self.assertIn(r'5 in \(127 mm\)', labels)
                # Cross-reference offsets point at the objects.
                xref = int(re.search(rb'startxref\n(\d+)', data).group(1))
                self.assertTrue(data[xref:].startswith(b'xref'))
                for number, offset in enumerate(re.findall(rb'(\d{10}) 00000 n', data), start=1):
                    self.assertTrue(data[int(offset):].startswith(f'{number} 0 obj'.encode()))

    def test_tiles_cover_the_board_exactly_once(self):
        (_, _), cols, rows = board_pdf.tiling('letter', 20, 1.0)
        covered = set()
        for r in range(len(rows)):
            for k in range(len(cols)):
                i0, j0 = sum(cols[:k]), sum(rows[:r])
                for i in range(i0, i0 + cols[k]):
                    for j in range(j0, j0 + rows[r]):
                        self.assertNotIn((i, j), covered)
                        covered.add((i, j))
        self.assertEqual(len(covered), 400)

    def test_single_sheet_maximum_windows(self):
        self.assertEqual(board_pdf.tiling('a4-max', 20, 1.0)[1:], ([7], [11]))
        self.assertEqual(board_pdf.tiling('letter-max', 20, 1.0)[1:], ([8], [10]))
        self.assertEqual(board_pdf.window(20, 7), 6)    # columns G-M
        self.assertEqual(board_pdf.window(20, 11), 4)   # rows 5-15
        with tempfile.TemporaryDirectory() as folder:
            path, count = board_pdf.write_pdf(Path(folder) / 'a4.pdf', 'a4-max')
            self.assertEqual(count, 1)
            text = page_streams(path.read_bytes())[0]
            # Window clip is exactly 7 x 11 in, centred on the A4 sheet.
            self.assertIn('re W n', text)
            self.assertIn(' 504.000 792.000 re W n', text)
            self.assertIn('(G5) Tj', text)
            self.assertIn('(M15) Tj', text)

    def test_layout_validation(self):
        with self.assertRaises(ValueError):
            board_pdf.tiling('tabloid', 20, 1.0)
        with self.assertRaises(ValueError):
            board_pdf.tiling('letter', 20, 9.0)


if __name__ == '__main__':
    unittest.main()
