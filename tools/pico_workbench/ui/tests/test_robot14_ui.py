import time
import queue
import tkinter as tk
from unittest.mock import Mock, patch
import unittest

import robot14_model as model
from robot14_tuning import Robot14Panel
from test_robot14_model import fsm, node, state


class Robot14UiTests(unittest.TestCase):
    def setUp(self):
        self.root=tk.Tk();self.root.withdraw()
        self.portpatch=patch('robot14_tuning.ports',return_value=[]);self.portpatch.start()
        self.panel=Robot14Panel(self.root)
        self.panel.window.withdraw()

    def tearDown(self):
        if not self.panel.closed:self.panel.destroy()
        self.portpatch.stop()
        self.root.destroy()

    def test_safe_layout(self):
        p=self.panel
        self.assertEqual(len(p.table.get_children()),14)
        for mid in range(1,15):
            values=p.table.item(str(mid),'values')
            bus,model_name=model.topology(mid)
            self.assertEqual(values[:3],(str(mid),f'CAN{bus}',model_name))
        self.assertIsNone(p.worker)
        for button in (p.kd_apply,p.enable_button,p.enable_all_button,p.apply_button,p.disable_button,p.stop_button,*p.mode_buttons.values()):
            self.assertEqual(str(button['state']),'disabled')

    def test_rate_tab_is_read_only_and_expires(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.connected = True
        core = model.Controller(0)
        core.token = 123
        for frame in [fsm(model.DEBUG,rc=True), *(node(i,11) for i in range(1,8))]:
            core.receive(frame, time.monotonic())
        for k, v in core.events: p.event(k, v)
        for stamp, frames in ((800, 0), (1800, 2100)):
            p.event('rate', dict(bus=2, hz=300, stamp=stamp, missed=0, deferred=0, gap_us=3400, rx=[frames//7]*7))
            p.event('activity', dict(stamp=stamp, idle=16000 if frames else 0, tx=12000 if frames else 0,
                rx=12000 if frames else 0, flags=0, gaps=0, invalid=0, peak=85.7, tec=2, rec=0, errors=3, lec=5))
            p.event('state', dict(stamp=stamp, can=[(0,)*5, (frames,frames,0,0,0), (0,)*5],
                latched=False, rejected=0, overruns=0, bad_frames=0, bms_valid=0, power_valid=0))
        p.window.after_cancel(p.timer)
        p.poll()
        self.assertIn('60.6%', p.rate_tabs[2].text.get())
        self.assertIn('硬件采样 60.0%', p.rate_tabs[2].text.get())
        self.assertIn('85.7%', p.rate_tabs[2].text.get())
        self.assertIn('40000 点', p.rate_tabs[2].text.get())
        tab = p.rate_tabs[2]
        self.assertIn('300.0', tab.text.get())
        self.assertIn('300 Hz/台 · 只读', tab.status.get())
        self.assertFalse(hasattr(tab, 'apply') or hasattr(tab, 'hz'))
        p.worker.submit.assert_not_called()
        tab.received -= 1
        p.update_rate(time.monotonic())
        self.assertNotIn('300 Hz', tab.status.get())

    def test_idle_activity_needs_no_rate_or_control_and_expires(self):
        p = self.panel
        p.connected = True
        for stamp in (0, 200):
            p.event('activity', dict(stamp=stamp, idle=stamp*38, tx=stamp, rx=stamp, flags=0,
                                     gaps=0, invalid=0, peak=6.2, tec=0, rec=0, errors=0, lec=0))
            p.event('state', dict(stamp=stamp, can=[(0,)*5, (stamp//5,stamp//5,0,0,0), (0,)*5],
                latched=False, rejected=0, overruns=0, bad_frames=0, bms_valid=0, power_valid=0))
        self.assertIn('硬件采样 5.0%', p.rate_tabs[2].text.get())
        self.assertIn('200 帧/s', p.rate_tabs[2].text.get())
        self.assertFalse(hasattr(p.rate_tabs[2], 'apply'))
        p.event('state', dict(p.health, stamp=400))
        self.assertIn('未收到', p.rate_tabs[2].text.get())
        self.assertNotIn('5.0%', p.rate_tabs[2].text.get())
        p.update_rate(time.monotonic() + 1)
        self.assertFalse(p.rate_tabs[2].samples)
        self.assertEqual(p.rate_tabs[2].text.get(), '等待 CAN2 计数')

    def test_fsm14_shows_activity_without_waiting_for_fsm7_rate(self):
        p = self.panel
        p.connected = True
        p.fsm = dict(members=0x3fff, state='ZERO_TORQUE', pending=False)
        p.update_rate(time.monotonic())
        self.assertIn('FSM14', p.rate_tabs[2].status.get())
        self.assertFalse(hasattr(p.rate_tabs[2], 'apply'))

    def test_fsm14_damping_independent_measurement_windows(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.connected = True
        c = model.Controller(0)
        c.token = 123
        for frame in [fsm(model.DAMPING, members=model.ALL_MASK), *(node(i, 11, command=(0,0,0,0,600))
                      for i in range(1,15))]:
            c.receive(frame, time.monotonic())
        for kind, value in c.events: p.event(kind, value)
        can2, can3 = p.rate_tabs.values()
        def publish(stamp):
            dt = (stamp - 100) / 1000
            for bus, measured in [(2, 300), (3, 298)]:
                p.event('rate', dict(bus=bus, stamp=stamp, hz=300, missed=0,
                                     deferred=0, gap_us=4200, rx=[round(dt * measured)] * 7))
            can = [(0,)*5, (round(2100 * dt),)*2 + (0,)*3, (round(2086 * dt),)*2 + (0,)*3]
            p.event('state', dict(stamp=stamp, can=can, latched=False, rejected=0,
                overruns=0, bad_frames=0, bms_valid=0, power_valid=0))
            p.update_rate(time.monotonic())

        publish(100)
        publish(1100)
        self.assertIn('ID 1–7', can2.text.get())
        self.assertIn('300.0', can2.text.get())
        self.assertIn('ID 8–14', can3.text.get())
        self.assertIn('298.0', can3.text.get())
        self.assertIn('2086 帧/s', can3.text.get())
        for tab in (can2, can3):
            self.assertIn('300 Hz/台 · 只读', tab.status.get())
            self.assertIn('帧长估算范围', tab.text.get())
            self.assertNotIn('零目标估算', tab.text.get())
        p.nodes[14]['phase'] = 'IDLE'
        publish(1300)
        self.assertEqual((len(can2.samples), len(can3.samples)), (3, 1))
        p.worker.submit.assert_not_called()
        p.event('closed', 'done')
        self.assertEqual(str(can3.tabs.tab(can3, 'state')), 'disabled')
        self.assertFalse(can2.samples or can3.samples)

    def test_group_buttons_follow_board_and_confirm_damping(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue()); p.connected = True
        c = model.Controller(0); c.token = 123
        def publish(frame):
            c.receive(frame, time.monotonic())
            for kind, value in c.events: p.event(kind, value)
            c.events.clear()
        def refresh():
            p.window.after_cancel(p.timer)
            p.poll()
        publish(state()); refresh()
        self.assertTrue(p.mode_buttons[model.DAMPING].instate(['disabled']))
        publish(fsm(model.DEBUG, rc=True)); refresh()
        self.assertIn('遥控器 CH5 已接管', p.fsm_text.get())
        self.assertTrue(p.mode_buttons[model.DAMPING].instate(['disabled']))
        self.assertFalse(p.mode_buttons[model.STANDBY].instate(['disabled']))
        self.assertEqual(str(p.stop_button['state']), 'normal')
        publish(fsm()); refresh()
        with patch('robot14_tuning.messagebox.askyesno',return_value=False) as ask:
            p.mode_buttons[model.DAMPING].invoke()
            ask.assert_called_once()
            self.assertIn('独立急停', ask.call_args.args[1])
        p.worker.submit.assert_not_called()
        with patch('robot14_tuning.messagebox.askyesno',return_value=True):
            p.mode_buttons[model.DAMPING].invoke()
        p.worker.submit.assert_called_once_with('mode',model.DAMPING)
        self.assertIn('ZERO_TORQUE',p.fsm_text.get())
        p.event('mode_request',model.DAMPING); publish(fsm(model.STANDBY,model.DAMPING)); refresh()
        self.assertTrue(p.mode_buttons[model.DEBUG].instate(['disabled']))
        p.mode_buttons[model.STANDBY].invoke()
        p.worker.submit.assert_called_with('mode',model.STANDBY)
        p.fsm_received -= 1; refresh()
        self.assertTrue(all(b.instate(['disabled']) for b in p.mode_buttons.values()))
        self.assertIn('过期',p.fsm_text.get())

    def test_group_kd_draft_rc_standby_and_confirmation(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.connected = True
        c = model.Controller(0)
        c.token = 123
        def refresh(*frames):
            for frame in frames:
                c.receive(frame, time.monotonic())
            for event in c.events:
                p.event(*event)
            c.events.clear()
            p.window.after_cancel(p.timer)
            p.poll()
        refresh(state(), fsm(rc=True), *(node(i) for i in range(1, 8)))
        self.assertTrue(p.kd_apply.instate(['disabled']))
        p.event('kd', 450)
        p.nodes[7]['v'] = .7
        refresh()
        self.assertTrue(p.kd_apply.instate(['!disabled']))
        self.assertTrue(p.mode_buttons[model.DAMPING].instate(['disabled']))
        self.assertEqual(p.kd_slider.get(), .45)
        p.kd_slider.set(.30)
        p.event('kd', 450)
        refresh()
        self.assertIn('未应用', p.kd_status.get())
        p.worker.submit.assert_not_called()
        p.kd_apply.invoke()
        p.worker.submit.assert_called_once_with('kd', 300)
        p.event('kd_pending', 300)
        refresh(fsm())
        self.assertTrue(p.kd_apply.instate(['disabled']))
        self.assertTrue(p.mode_buttons[model.DAMPING].instate(['disabled']))
        p.event('kd_pending', None)
        p.event('kd', 300)
        refresh(fsm(model.DEBUG))
        self.assertTrue(p.kd_apply.instate(['disabled']))
        p.kd_received -= 1
        refresh(fsm())
        self.assertTrue(p.kd_apply.instate(['disabled']))
        p.event('kd', 0)
        refresh()
        self.assertIn('无阻尼力矩', p.kd_status.get())
        with patch('robot14_tuning.messagebox.askyesno', return_value=False) as ask:
            p.mode_buttons[model.DAMPING].invoke()
            self.assertIn('无阻尼力矩', ask.call_args.args[1])
            self.assertIn('滑块值未应用', ask.call_args.args[1])
        p.event('closed', '断开')
        refresh()
        self.assertTrue(p.kd_apply.instate(['disabled']))
        self.assertIsNone(p.kd_milli)

    def test_edit_and_selection_do_not_apply(self):
        p=self.panel;p.worker=Mock();p.connected=True
        for value in p.values:value.set('0.2')
        self.assertFalse(p.worker.submit.called)
        p.motor.set('14');p.selected()
        self.assertEqual([v.get() for v in p.values],['0']*5)
        p.worker.submit.assert_called_once_with('select',14)

    def test_telemetry_stale_and_fault_rendering(self):
        p=self.panel;now=time.monotonic();p.connected=True
        p.event('node',model.decode_node(node(1,11)[3],100,now));p.update_table(now)
        self.assertIn('ACTIVE',p.table.item('1','values')[3])
        self.assertEqual(p.table.item('1','values')[4],'0.000')
        p.update_table(now+.31)
        self.assertIn('过期',p.table.item('1','values')[3])
        self.assertEqual(p.table.item('1','values')[4],'—')
        p.draw(now)
        self.assertTrue(p.scope.find_all())

    def test_enable_requires_one_confirmation_in_same_session(self):
        p = self.panel
        p.worker = Mock()
        p.connected = True
        with patch('robot14_tuning.messagebox.askyesno', return_value=False) as ask:
            p.enable()
            ask.assert_called_once()
            self.assertEqual(ask.call_args.kwargs['default'], 'no')
            self.assertIn('独立急停', ask.call_args.args[1])
            self.assertIn('10 秒', ask.call_args.args[1])
        p.worker.submit.assert_not_called()
        def disconnect(*args, **kwargs):
            p.connected = False
            return True
        with patch('robot14_tuning.messagebox.askyesno', side_effect=disconnect):
            p.enable()
        p.worker.submit.assert_not_called()

    def test_reset_requires_confirmation(self):
        p=self.panel
        with patch('robot14_tuning.messagebox.askyesno',return_value=False):
            p.reset_mcu()
        self.assertFalse(p.resetting)
        with patch('robot14_tuning.messagebox.askyesno',return_value=True), \
             patch('robot14_tuning.threading.Thread') as th:
            p.reset_mcu()
        self.assertTrue(p.resetting)
        th.return_value.start.assert_called_once()

    def test_enable_all_requires_safety_and_queues_ready(self):
        p=self.panel;p.worker=Mock();p.connected=True;now=time.monotonic()
        for mid in (1,2): p.event('node',model.decode_node(node(mid)[3],100,now))
        with patch('robot14_tuning.messagebox.askyesno', return_value=False) as ask:
            p.enable_all();ask.assert_called_once()
            self.assertIn('独立急停', ask.call_args.args[1])
        self.assertFalse(p.worker.submit.called)
        with patch('robot14_tuning.messagebox.askyesno',return_value=True) as ask:
            p.enable_all()
        self.assertIn('ID1',ask.call_args.args[1]);self.assertIn('ID2',ask.call_args.args[1])
        p.worker.submit.assert_called_once_with('enable_all',[1,2],10.0)

    def test_explicit_confirmation_zero_enable(self):
        p=self.panel;p.worker=Mock();p.connected=True;p.motor.set('14')
        with patch('robot14_tuning.messagebox.askyesno',return_value=True) as ask:
            p.enable();self.assertIn('CAN3 / RS10P / ID14',ask.call_args.args[1])
        p.worker.submit.assert_called_once_with('enable',14,10.0)

    def test_moving_debug_member_available_in_both_enable_buttons(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.connected = True
        c = model.Controller(0)
        c.token = 123
        c.receive(state(), time.monotonic())
        c.receive(node(1), time.monotonic())
        for kind, value in c.events: p.event(kind, value)
        p.nodes[1]['v'] = -3
        for mode, disabled in ((model.STANDBY, True), (model.DEBUG, False)):
            c.receive(fsm(mode), time.monotonic())
            p.event('fsm', c.fsm)
            p.window.after_cancel(p.timer)
            p.poll()
            for button in (p.enable_button, p.enable_all_button):
                self.assertEqual(button.instate(['disabled']), disabled)
        with patch('robot14_tuning.messagebox.askyesno', return_value=True):
            p.enable_all_button.invoke()
        p.worker.submit.assert_called_once_with('enable_all', [1], 10.0)

    def test_health_invalid_is_not_zero_volts(self):
        p=self.panel
        c=model.Controller(0,nonce=1);c.token=123;c.receive(state(),0)
        p.event('state',c.events[-1][1])
        self.assertIn('无有效电压',p.health_text.get())
        self.assertNotIn('0.00 V',p.health_text.get())

    def test_error_survives_close(self):
        p=self.panel;p.event('error','固件不匹配');p.event('closed','已关闭')
        self.assertIn('固件不匹配',p.status.get())

    def test_build_only_selected_preset(self):
        panel = self.panel
        self.assertEqual(panel.build_type.get(), 'Debug')
        self.assertEqual(set(panel.preset['values']), {'Robot14-FSM7', 'Robot14-FSM14', 'RcBench'})
        with patch('robot14_tuning.subprocess.run') as run:
            from itertools import product
            for label, kind in product(panel.preset['values'], ('Debug', 'Release')):
                panel.preset.set(label)
                panel.build_type.set(kind)
                name = label if kind == 'Debug' else label + '-Release'
                panel.build()
                panel.build_thread.join(timeout=3)
                self.assertFalse(panel.build_thread.is_alive())
                self.assertEqual([call.args[0] for call in run.call_args_list], [
                    ['cmake', '--preset', name], ['cmake', '--build', '--preset', name, '--parallel', '4']])
                self.assertIsNone(panel.worker)
                run.reset_mock()
                panel.event('build_done', None)

    def test_recording_requires_click_and_resets_on_close(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.event('info', {'uid':'test'})
        p.worker.set_recording.assert_not_called()
        p.toggle_recording()
        p.worker.set_recording.assert_called_once_with(True)
        p.event('recording', 'test-log')
        self.assertTrue(p.recording)
        p.toggle_recording()
        p.worker.set_recording.assert_called_with(False)
        p.event('saved', 'test-log')
        p.event('closed', '连接已关闭')
        self.assertFalse(p.recording)
        self.assertFalse(p.record_pending)
        self.assertFalse(p.worker.submit.called)

    def test_refresh_prefers_board_and_clears_missing_port(self):
        import robot14_tuning as ui
        self.portpatch.stop()
        with patch.object(ui, 'comports', return_value=[
                Mock(device='A', description='other', vid=None),
                Mock(device='B', description='ST-LINK', vid=0x0483)]) as scan:
            self.panel.refresh()
            self.assertEqual(self.panel.port.current(), 1)
            scan.return_value = []
            self.panel.refresh()
            self.assertEqual(self.panel.port.get(), '')


if __name__=='__main__':unittest.main()
