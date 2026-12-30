import time
import queue
import tkinter as tk
from unittest.mock import Mock, patch
import unittest

import robot14_model as model
from robot14_tuning import Robot14Panel
from test_robot14_model import fsm as leg_fsm, node, state


def fsm(*args, **kwargs):
    kind, stamp, token, payload = leg_fsm(*args, **kwargs)
    data = list(model.FSM_DATA.unpack(payload))
    data[4:6] = [0x3fff, 0x3fff]
    return kind, stamp, token, model.FSM_DATA.pack(*data)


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
        self.assertFalse(p.operator.get())
        for button in (p.enable_button,p.enable_all_button,p.apply_button,p.disable_button,p.stop_button,*p.mode_buttons.values()):
            self.assertEqual(str(button['state']),'disabled')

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
        with patch('robot14_tuning.messagebox.showwarning') as warn:
            p.mode_buttons[model.DAMPING].invoke(); warn.assert_called_once()
        p.operator.set(True)
        with patch('robot14_tuning.messagebox.askyesno',return_value=False):
            p.mode_buttons[model.DAMPING].invoke()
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

    def test_enable_requires_hardware_checkbox(self):
        p=self.panel;p.worker=Mock()
        with patch('robot14_tuning.messagebox.showwarning') as warn:
            p.enable();warn.assert_called_once()
        self.assertFalse(p.worker.submit.called)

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
        p=self.panel;p.worker=Mock();now=time.monotonic()
        for mid in (1,2): p.event('node',model.decode_node(node(mid)[3],100,now))
        with patch('robot14_tuning.messagebox.showwarning') as warn:
            p.enable_all();warn.assert_called_once()
        self.assertFalse(p.worker.submit.called)
        p.operator.set(True)
        with patch('robot14_tuning.messagebox.askyesno',return_value=True) as ask:
            p.enable_all()
        self.assertIn('ID1',ask.call_args.args[1]);self.assertIn('ID2',ask.call_args.args[1])
        p.worker.submit.assert_called_once_with('enable_all',[1,2],10.0)

    def test_explicit_confirmation_zero_enable(self):
        p=self.panel;p.worker=Mock();p.operator.set(True);p.motor.set('14')
        with patch('robot14_tuning.messagebox.askyesno',return_value=True) as ask:
            p.enable();self.assertIn('CAN3 / RS10P / ID14',ask.call_args.args[1])
        p.worker.submit.assert_called_once_with('enable',14,10.0)

    def test_moving_debug_member_available_in_both_enable_buttons(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.connected = True
        p.operator.set(True)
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
        self.assertFalse(hasattr(panel,'preset'))
        with patch('engine.Manager.start') as start:
            from itertools import product
            for ids, kind in product(((1,8,14),tuple(range(1,15))), ('Debug', 'Release')):
                panel.set_members(ids)
                panel.build_type.set(kind)
                name = 'Robot14-' + kind + ('-M2081' if len(ids)==3 else '')
                panel.build()
                start.assert_called_once_with('build', name)
                self.assertIsNone(panel.worker)
                start.reset_mock()
                panel.build_job = None
                panel.building = False

    def test_recording_requires_click_and_resets_on_close(self):
        p = self.panel
        p.worker = Mock(events=queue.Queue())
        p.event('info', {'uid':'test', 'signature':model.SIGNATURE})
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
