"""Presentation checks only. No serial ports, builds or motor commands."""
import tkinter as tk
from tkinter import ttk
import unittest
from unittest.mock import patch

import native


class LabWindows(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        self.root.withdraw()
        with patch('native.ports', return_value=[]), patch.object(self.root, 'after'):
            self.app = native.Desktop(self.root)

    def test_board_fsm_allows_maximize_and_keeps_local_grab(self):
        with patch('board_fsm_panel.ports', return_value=[]):
            panel = self.app.open_board_fsm()
        self.addCleanup(panel.close)
        self.assertFalse(panel.window.transient())
        self.assertTrue(all(panel.window.resizable()))
        self.assertIs(self.root.grab_current(), panel.window)

    def test_ch5_guide_is_offline_and_restores_panel(self):
        with patch.object(self.app.manager, "start") as start, patch("board_fsm_panel.ports", return_value=[]):
            self.app.open_rc_bench()
            self.assertEqual(self.app.wiring_button.winfo_manager(), "pack")
            self.app.wiring_button.invoke()
            guide = self.root._ch5_wiring
            self.app.wiring_button.invoke()
            self.assertIs(self.root._ch5_wiring, guide)
            guide.destroy()
            panel = self.app.open_board_fsm()
            self.addCleanup(panel.close)
            panel.wiring_button.invoke()
            self.assertIs(self.root.grab_current(), panel.window._ch5_wiring)
            panel.window._ch5_wiring.destroy()
            self.assertIs(self.root.grab_current(), panel.window)
            start.assert_not_called()

    def test_history_is_separate_and_preserves_selection(self):
        import catalog
        a = self.app
        self.assertEqual(a.mode_id(), "Robot14-Debug")
        self.assertIn("Dual-Read-500K", {p["id"] for p in a.profiles})
        with patch.object(a.manager, 'start') as start:
            win = a.open_history()
            self.assertIs(win, a.open_history())
            self.assertIsInstance(win, tk.Toplevel)
            self.assertTrue(a.history_buttons.keys().isdisjoint(a.action_buttons))
            self.assertEqual(a.mode_id(), "Robot14-Debug")
            self.assertFalse(any(p["cmake_options"].get("PICO_APP") in native.LEGACY_APPS for p in a.profiles))
            self.assertIn("MotorFsm7", {p["id"] for p in catalog.profiles()})
            win.destroy()
            a.refresh_profiles("MotorFsm7")
            self.assertEqual(a.mode_id(), "MotorFsm7")
            a.mode.current(next(i for i,p in enumerate(a.profiles) if p["id"]=="Robot14-Debug"))
            a.change_mode(object())
            self.assertNotIn("MotorFsm7", {p["id"] for p in a.profiles})
            start.assert_not_called()

    def test_active_references(self):
        self.app.references()
        dialog = next(c for c in self.root.winfo_children() if isinstance(c, tk.Toplevel))
        book = next(c for c in dialog.winfo_children() if isinstance(c, ttk.Notebook))
        self.assertIn('CAN2', book.tab(0,'text'))
        frame = book.nametowidget(book.tabs()[0])
        text = next(c for c in frame.winfo_children() if isinstance(c, tk.Text))
        self.assertIn('FDCAN2', text.get('1.0','end'))

    def test_protocol_panels_do_not_start_jobs(self):
        with patch.object(self.app.manager, 'start') as start:
            self.app.open_uart279()
            self.app.open_mcu_sim()
            windows = [c for c in self.root.winfo_children() if isinstance(c, tk.Toplevel)]
            self.assertEqual(len(windows), 2)
            book = next(c for page in windows[0].winfo_children() for c in page.winfo_children()
                        if isinstance(c, ttk.Notebook))
            self.assertEqual(len(book.tabs()), 4)
            self.assertEqual(book.cget('style'), 'Lab.TNotebook')
            start.assert_not_called()

    def test_scope_toggle_preserves_inputs_and_stop(self):
        with patch('motor_tuning.comports',return_value=[]):
            panel = self.app.open_motor_enable('dual_tuning')
        self.addCleanup(panel.destroy)
        panel.window.transient('')
        panel.window.geometry('1000x780')
        self.root.update()
        self.assertTrue(panel.current_slider2.reset_button.winfo_ismapped())
        panel.angle.set('1.2')
        panel.zoom_scope.invoke()
        self.root.update()
        self.assertTrue(panel.stop_button.winfo_ismapped())
        self.assertTrue(panel.scope.canvas.winfo_height() > 150)
        self.assertTrue(panel.scope2.canvas.winfo_height() > 150)
        panel.zoom_scope.invoke()
        self.root.update()
        self.assertTrue(panel.controls.winfo_ismapped())
        self.assertEqual(panel.angle.get(), '1.2')
        self.assertTrue(panel.start_button.instate(['disabled']))
        self.assertTrue(panel.commands.empty())
