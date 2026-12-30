import json
from pathlib import Path
import tempfile
import tkinter as tk
import unittest
from unittest.mock import patch

import catalog
import engine
import native
import platform_tools as tools
import workspace
from board_fsm_report import led_text
from test_desk import FakeSerial


class IntegrationTests(unittest.TestCase):
    def test_profiles_match_upstream_presets_and_have_separate_outputs(self):
        root = tools.project_dir('RcBench')
        presets = json.loads((root/'CMakePresets.json').read_text())['configurePresets']
        base = presets[0]['cacheVariables']
        outputs = set()
        for preset in presets[1:]:
            mode = preset['name']
            profile = catalog.profile(mode)
            parent = next(p for p in presets if p['name'] == preset['inherits'])
            options = {**base, **parent['cacheVariables'], **preset['cacheVariables']}
            self.assertEqual(profile['build_type'], options.pop('CMAKE_BUILD_TYPE'))
            self.assertEqual(profile['cmake_options'], options)
            self.assertEqual(root, tools.project_dir(mode))
            self.assertNotIn(tools.image_for(mode), outputs)
            outputs.add(tools.image_for(mode))
            path, entry = workspace.prepare(mode)
            self.assertEqual(entry.name, 'rc_bench.c' if mode.startswith('RcBench') else 'robot_app.c')
            self.assertTrue(entry.is_file())
            self.assertIn(mode, path.name)
        self.assertNotEqual(root, tools.project_dir('BoardFsm'))
        self.assertNotEqual(root, tools.project_dir('MotorFsm7'))
        self.assertEqual(len(outputs), 4)

    def test_no_board_led_in_any_console_firmware(self):
        for project in {tools.project_dir(mode) for mode in ('Loopback', 'BoardFsm', 'RcBench')}:
            cfg = dict(line.split('=', 1) for line in (project/'PICO_CAN.ioc').read_text().splitlines() if '=' in line)
            pins = [cfg[f'Mcu.Pin{i}'] for i in range(int(cfg['Mcu.PinsNb']))]
            self.assertNotIn('PA5', pins)
            self.assertNotIn('PA5.Signal', cfg)
            for pin in ('PB0', 'PB1', 'PB2'):
                self.assertEqual(pins.count(pin), 1)
                self.assertEqual(cfg[pin+'.Signal'], 'GPIO_Output')
            for folder in ('Core/Src', 'App'):
                for file in (project/folder).rglob('*.c'):
                    self.assertNotRegex(file.read_text(errors='replace'), r'\bGPIO_PIN_5\b|\bPA5\b', str(file))

    def test_new_and_old_serial_status_are_distinguished(self):
        state = dict(state='FAULT_LOCKED', pending='0', led_scheme='COUNTED')
        self.assertEqual(led_text(state), '熄灭')
        state['io'] = 'PB1_PB2_PB0'
        self.assertIn('双鸣', led_text(state))
        for count, mode in enumerate(('ZERO_TORQUE','DAMPING','DEBUG_RESERVED'), 1):
            state['state'] = mode
            self.assertIn(f'短鸣 {count} 声', led_text(state))
        state['pending'] = '1'
        self.assertIn('静音', led_text(state))

    def test_rc_text_capture_and_robot_binary_separation(self):
        data = b'RC_TEST CH5 width_us=1520 period_us=20000 stable=3 state=DAMPING\r\n'
        with tempfile.TemporaryDirectory() as folder, patch.object(engine, 'LOGS', Path(folder)), \
                patch.object(engine, 'RECORDS', Path(folder)):
            manager = engine.Manager()
            job = engine.Job('board', 'RcBench')
            job.profile['capture_seconds'] = 2
            with patch.object(manager, '_serial', return_value=FakeSerial(data)), \
                    patch.object(engine.time, 'monotonic', side_effect=range(50)):
                self.assertTrue(manager._do_board(job)['capture_only'])
            self.assertIn('state=DAMPING', (Path(folder)/job.files[0]).read_text())
            with self.assertRaisesRegex(ValueError, 'Robot14'):
                manager._do_board(engine.Job('board', 'Robot14-Debug-M007F'))

    def test_seven_motor_panel_no_checkbox(self):
        import time
        from unittest.mock import Mock
        from robot14_tuning import Robot14Panel, DAMPING
        root = tk.Tk()
        root.withdraw()
        try:
            with patch('robot14_tuning.ports', return_value=[]):
                panel = Robot14Panel(root, mask=0x007f)
            self.assertIsNone(panel.operator)
            panel.worker = Mock()
            panel.connected = True
            panel.fsm = dict(members=127, state='ZERO_TORQUE', pending=False)
            panel.nodes = {i: dict(id=i, faults=0, fault_word=0, phase='IDLE', received=time.monotonic(), flags=3,
                                   v=0, p_age=0, v_age=0) for i in panel.ids}
            with patch('robot14_tuning.messagebox.showwarning') as warning, \
                    patch('robot14_tuning.messagebox.askyesno', return_value=False) as ask:
                panel.enable()
                panel.enable_all()
                panel.switch_mode(DAMPING)
                warning.assert_not_called()
                self.assertEqual(ask.call_count, 3)
                panel.worker.submit.assert_not_called()
                ask.return_value = True
                panel.switch_mode(DAMPING)
                panel.worker.submit.assert_called_once_with('mode', DAMPING)
                panel.apply()
                self.assertEqual(panel.worker.submit.call_args.args[0], 'apply')
            panel.destroy()
        finally:
            root.destroy()

    def test_leg_kd_slider(self):
        import time, queue
        from unittest.mock import Mock
        from robot14_tuning import Robot14Panel
        root = tk.Tk()
        root.withdraw()
        try:
            with patch('robot14_tuning.ports', return_value=[]):
                p = Robot14Panel(root, mask=0x007f)
            self.assertTrue(p.kd_apply.instate(['disabled']))
            p.worker = Mock(events=queue.Queue())
            p.connected = True
            p.health = {}
            p.health_received = p.fsm_received = time.monotonic()
            p.fsm = dict(members=127, state='ZERO_TORQUE', pending=False)
            p.nodes = {i: dict(id=i, faults=0, fault_word=0, phase='IDLE', received=time.monotonic(), flags=3,
                               v=0, p_age=0, v_age=0) for i in p.ids}
            p.event('kd', 450)
            self.assertEqual(p.kd_slider.get(), .45)
            p.kd_slider.set(.3)
            p.event('kd', 450)
            def refresh():
                p.window.after_cancel(p.timer)
                with patch.object(p, 'update_table'):
                    p.poll()
            refresh()
            self.assertIn('未应用', p.kd_status.get())
            p.worker.submit.assert_not_called()
            p.kd_apply.invoke()
            p.worker.submit.assert_called_once_with('kd', 300)
            p.event('kd', 300)
            p.fsm['state'] = 'DAMPING'
            refresh()
            self.assertIn('0.30', p.kd_status.get())
            self.assertTrue(p.kd_apply.instate(['disabled']))
            p.destroy()
        finally:
            root.destroy()

    def test_seven_motor_routing(self):
        root = tk.Tk()
        root.withdraw()
        try:
            with patch('native.ports', return_value=[]), patch('robot14_tuning.ports',return_value=[]):
                app = native.Desktop(root)
                app.refresh_profiles('Robot14-Debug-M007F')
                app.action_buttons['robot14'].invoke()
                panel = app.robot14_panel
                self.assertEqual(panel.mask, 0x7f)
                self.assertEqual(app.mode_id(), 'Robot14-Debug-M007F')
                self.assertEqual(panel.motor_combo['values'], tuple('1234567'))
                self.assertEqual(panel.table.get_children(), tuple('1234567'))
                self.assertTrue(panel.kd_apply.instate(['disabled']))
                with patch('robot14_tuning.subprocess.Popen') as start:
                    start.return_value.poll.return_value = 0
                    panel.launch_ros('sim')
                    self.assertEqual(start.call_args.args[0][-3:], ['sim','--mask','0x7f'])
                panel.close()
        finally:
            root.destroy()

    def test_leg_guards(self):
        from types import SimpleNamespace
        from robot14_model import Action, check_leg_action, group_ids
        preset, mask, excluded = 'Robot14-Debug-M007F', 127, 8
        ids = group_ids(mask)
        core = SimpleNamespace(fsm=None, fsm_rx=1, nodes={}, deadlines={}, stopping={})
        mode = Action('mode', (2,))
        for core.fsm in (None, dict(members=0x3f), dict(members=0x3fff)):
            with self.assertRaises(ValueError):
                check_leg_action(core, mode, 1, ids)
        core.fsm = dict(members=mask, pending=False, state="ZERO_TORQUE")
        check_leg_action(core, mode, 1, ids)
        for action, now in [(mode, 2), (Action('enable', (excluded, 10)), 1),
                            (Action('enable_all', (ids, 10)), 1)]:
            with self.assertRaises(ValueError):
                check_leg_action(core, action, now, ids)
        core.nodes = {i: dict(id=i, faults=0, fault_word=0, phase='IDLE', received=1, flags=3, v=0, p_age=0, v_age=0)
                      for i in ids}
        check_leg_action(core, Action('enable_all', (ids, 10)), 1, ids)

    def test_desktop_routing_and_build_are_explicit(self):
        root = tk.Tk()
        root.withdraw()
        try:
            with patch('native.ports', return_value=[]), patch('robot14_tuning.ports', return_value=[]):
                app = native.Desktop(root)
                self.assertTrue({'history','board_fsm','robot14','rc_bench','signals'} <= app.action_buttons.keys())
                app.action_buttons['history'].invoke()
                self.assertTrue({'pid_sim','mcu_sim','uart279','motor_fsm7','speed','position',
                                 'dual_tuning','dual_position'} <= app.history_buttons.keys())
                app.history_window.destroy()
                app.action_buttons['rc_bench'].invoke()
                self.assertEqual(app.mode_id(), 'RcBench')
                guide = app.show_signals()
                guide.destroy()
                app.refresh_profiles('Robot14-Debug')
                with patch.object(app.manager, 'start') as start:
                    panel = app.start('board')
                    self.assertEqual(panel.profile_id(), 'Robot14-Debug')
                    self.assertIsNone(panel.worker)
                    start.assert_not_called()
                    panel.set_members(list(range(1,8)))
                    job = engine.Job('build', 'Robot14-Debug-M007F')
                    job.status = 'pass'
                    start.return_value = job
                    panel.build()
                    start.assert_called_once_with('build', 'Robot14-Debug-M007F')
                    self.assertEqual(app.mode_id(), 'Robot14-Debug-M007F')
                    panel.window.after_cancel(panel.timer)
                    panel.poll()
                    self.assertFalse(panel.building)
                    self.assertIn('未烧录', panel.status.get())
                    panel.close()
                    self.assertTrue(panel.closed)
                    self.assertIsNone(root.grab_current())
                    key, preset, ids = 'robot14', 'Robot14-Debug-M007F', tuple('1234567')
                    app.action_buttons[key].invoke()
                    panel = app.robot14_panel
                    self.assertEqual(app.mode_id(), preset)
                    self.assertEqual(panel.table.get_children(), ids)
                    self.assertEqual(panel.motor_combo['values'], ids)
                    self.assertIsNone(panel.worker)
                    panel.fsm = dict(members=0x3f)
                    import time
                    panel.fsm_received = time.monotonic()
                    panel.window.after_cancel(panel.timer)
                    panel.poll()
                    self.assertIn('固件不匹配', panel.fsm_text.get())
                    self.assertEqual(panel.build_button['text'], '编译固件')
                    self.assertEqual(panel.flash_button['text'], '烧录固件')
                    start.reset_mock()
                    job = engine.Job('build', preset)
                    start.return_value = job
                    panel.build_button.invoke()
                    start.assert_called_once_with('build', preset)
                    panel.window.after_cancel(panel.timer)
                    panel.poll()
                    self.assertTrue(panel.flash_button.instate(['disabled']))
                    job.status = 'pass'
                    panel.window.after_cancel(panel.timer)
                    panel.poll()
                    start.reset_mock()
                    with patch('robot14_tuning.messagebox.askyesno', return_value=False):
                        panel.flash_button.invoke()
                    start.assert_not_called()
                    job = engine.Job('flash', preset)
                    start.return_value = job
                    with patch('robot14_tuning.messagebox.askyesno', return_value=True):
                        panel.flash_button.invoke()
                    start.assert_called_once_with('flash', preset)
                    job.status = 'pass'
                    panel.window.after_cancel(panel.timer)
                    panel.poll()
                    self.assertIn('烧录并校验完成', panel.status.get())
                    panel.close()
        finally:
            root.destroy()
