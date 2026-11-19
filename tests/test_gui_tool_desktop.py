"""Tool tab end to end with a fake ros2: change needle, lock physical work, live check, confirm."""
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/surface_printing_gui'))
sys.path.insert(0, str(ROOT / 'src/ur5e_toolheads'))


@unittest.skipUnless(os.environ.get('DISPLAY'), 'Requires a desktop/virtual X display')
class ToolTabDesktop(unittest.TestCase):
    def test_change_needle_and_confirm_in_gui(self):
        import tkinter as tk
        from tkinter import messagebox
        from surface_printing_gui import tool_config as tc
        from surface_printing_gui.app import PrintingApp
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            tool = d / tc.TOOL_FILE
            tool.parent.mkdir(parents=True)
            shutil.copy(ROOT / tc.TOOL_FILE, tool)
            installed = d / tc.INSTALLED_FILE
            installed.parent.mkdir(parents=True)
            installed.symlink_to(tool)
            (d / 'bin').mkdir()
            tf = d / 'tf.txt'
            fake = d / 'bin/ros2'
            fake.write_text('#!/usr/bin/env python3\nimport sys,pathlib\n'
                            "if 'tf2_echo' in sys.argv:\n"
                            f" print('- Translation: ['+pathlib.Path('{tf}').read_text()+']',flush=True)\n")
            fake.chmod(0o755)
            env = {'PATH': str(d / 'bin') + os.pathsep + os.environ['PATH'],
                   'AMENT_PREFIX_PATH': str(d / 'install')}
            with patch.dict(os.environ, env), patch.object(tc, 'BACKUP_DIR', d / 'backups'), \
                    patch.object(tc, 'PRESET_FILE', d / 'presets.yaml'), \
                    patch.object(messagebox, 'askyesno', return_value=True), \
                    patch.object(messagebox, 'showerror', side_effect=AssertionError):
                root = tk.Tk()
                self.addCleanup(self.destroy, root)
                app = PrintingApp(root, str(d), str(d))
                page = app.tool
                app.notebook.select(6)
                self.assertTrue(page.calibrated())
                # Primary preset is the short needle: 108 mm flange-to-tip.
                self.assertEqual((app.get('tool_mode'), app.get('tool_value')), ('flange', '108'))
                root.update()
                self.assertAlmostEqual(page.result['flange_to_tip_mm'], 108.0, places=6)
                page.apply()
                self.assertFalse(tc.load(d)['calibrated'])
                self.assertFalse(page.calibrated())
                app.variables['mode'].set('physical')
                self.assertTrue(app.tool_blocks_physical())
                with self.assertRaises(ValueError):
                    app.require_tool()
                # Live TF still shows the old 200 mm needle: confirmation stays locked.
                tf.write_text('0.096750, 0.002000, 0.298015')
                page.check_live()
                self.wait(root, lambda: app.task is None and page.live_tip is not None)
                self.assertFalse(page.live_matches())
                page.measured.set(True)
                root.update()
                self.assertEqual(str(page.confirm_button.cget('state')), 'disabled')
                # After a restart the live TF shows the new tip.
                expected = tc.tip_in_tool0(tc.load(d))
                tf.write_text(', '.join(f'{v:.6f}' for v in expected))
                page.check_live()
                self.wait(root, lambda: app.task is None and page.live_matches())
                root.update()
                self.assertEqual(str(page.confirm_button.cget('state')), 'normal')
                page.confirm()
                self.assertTrue(tc.load(d)['calibrated'])
                self.assertFalse(app.tool_blocks_physical())
                # Undo restores the previous file (200 mm needle, calibrated).
                app.variables['mode'].set('mock')
                page.apply()
                page.undo()
                self.assertTrue(tc.load(d)['calibrated'])
                self.assertAlmostEqual(tc.load(d)['needle_length_mm'], 108.0 - 98.01536, places=4)

    def wait(self, root, predicate):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            root.update()
            if predicate():
                return
            time.sleep(0.01)
        self.fail('condition not reached')

    def destroy(self, root):
        for callback in root.tk.call('after', 'info'):
            root.after_cancel(callback)
        root.destroy()


if __name__ == '__main__':
    unittest.main()
