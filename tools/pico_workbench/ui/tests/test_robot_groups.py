"""Offline coverage of the shared motor window, selection and wire protocol."""
import unittest
from unittest.mock import patch
from tkinter import Tk, ttk
from types import SimpleNamespace

import catalog
import native
import platform_tools
import robot14_model as model
from test_robot14_model import node


class GroupTests(unittest.TestCase):
    def test_build_isolation(self):
        base = 'Robot14-Debug'
        names = [base, base+'-M2081', 'Robot14-Release-M2081', 'Robot14-Debug-M0064']
        self.assertEqual(len(set(map(platform_tools.build_dir, names))), 4)
        for name, mask in zip(names, (0x3fff, 0x2081, 0x2081, 0x64)):
            profile = catalog.profile(name)
            self.assertEqual(profile['cmake_options']['PICO_ROBOT_MEMBER_MASK'], f'0x{mask:04X}')
            self.assertEqual(profile['build_type'], 'Release' if name.startswith('Robot14-Release') else 'Debug')
        for name in (base+'-M0000', base+'-M4000', 'Robot14-Release-MFFFF'):
            with self.assertRaises(ValueError):
                catalog.profile(name)

    def test_membership(self):
        ids = model.group_ids(0x2081)
        self.assertEqual(ids, (1,8,14))
        core = SimpleNamespace(fsm=dict(members=0x2081), fsm_rx=1)
        model.check_leg_action(core, model.Action('drive_enable', (14,10,5)), 1, ids)
        for action in ('enable','drive_enable','drive_apply','apply','select','disable'):
            with self.assertRaises(ValueError):
                model.check_leg_action(core, model.Action(action, (7,)), 1, ids)
        core.fsm['members'] = 0x3fff
        with self.assertRaises(ValueError):
            model.check_leg_action(core, model.Action('mode', (model.DAMPING,)), 1, ids)
        can = [[0,0,0],[0,0,1],[0,0,0]]
        self.assertIsNone(model.bus_fault(can, (14,)))
        can[2][2] = 1
        self.assertEqual(model.bus_fault(can, (14,)), 3)

    def test_grouped_telemetry(self):
        c = model.Controller(0, grouped=True)
        c.step(0)
        self.assertEqual(model.Parser().feed(c.outbox[0])[0][1], model.HELLO_GROUPED)
        c.token = 123
        payload = b''.join(node(i)[3] for i in (1,8,14))
        packet = model.packet(model.NODES, 100, 123, payload)
        parser = model.Parser()
        self.assertEqual(parser.feed(packet[:50]), [])
        for frame in parser.feed(packet[50:]):
            c.receive(frame, 1)
        self.assertEqual(list(c.nodes), [1,8,14])
        self.assertEqual(c.nodes[14]['bus'], 3)
        self.assertFalse(parser.feed(model.packet(model.NODES, 101, 123, payload[:-1])))
        self.assertEqual(parser.bad, 1)

    @patch('native.ports', return_value=[])
    @patch('robot14_tuning.ports', return_value=[])
    def test_picker_and_reopen(self, *_):
        root = Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        app = native.Desktop(root)
        panel = app.open_robot14()
        panel.window.withdraw()
        panel.set_members((3,6,7))
        self.assertEqual(app.mode_id(), 'Robot14-Debug-M0064')
        panel.reference.set('0.04')
        panel.set_members(model.ALL_IDS)
        self.assertEqual(panel.reference.get(), '0')
        self.assertEqual(len(panel.table.get_children()), 14)
        self.assertEqual(panel.drive_combo['values'], tuple(model.DRIVES.values()))
        def walk(w):
            for child in w.winfo_children():
                yield child
                yield from walk(child)
        win = panel.edit_members()
        widgets = {w.cget('text'): w for w in walk(win) if isinstance(w, (ttk.Button,ttk.Checkbutton))}
        widgets['一键删除全部'].invoke()
        self.assertTrue(widgets['应用清单'].instate(['disabled']))
        widgets['一键添加全部'].invoke()
        self.assertTrue(widgets['应用清单'].instate(['!disabled']))
        widgets['一键删除全部'].invoke()
        for key, button in widgets.items():
            if key.startswith(('ID 01 ', 'ID 08 ', 'ID 14 ')):
                button.invoke()
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp)/'motors.json'
            with patch('robot14_tuning.filedialog.asksaveasfilename',return_value=file):
                widgets['保存清单'].invoke()
            widgets['CAN2（1–7）'].invoke()
            widgets['CAN3（8–14）'].invoke()
            with patch('robot14_tuning.filedialog.askopenfilename',return_value=file):
                widgets['加载清单'].invoke()
                file.write_text('{"format":"Robot14-v1","ids":[1,15]}')
                with patch('robot14_tuning.messagebox.showerror') as err:
                    widgets['加载清单'].invoke()
                    err.assert_called_once()
        widgets['应用清单'].invoke()
        self.assertEqual(panel.ids, (1,8,14))
        self.assertEqual(panel.motor_combo['values'], ('1','8','14'))
        self.assertEqual(panel.table.get_children(), ('1','8','14'))
        self.assertEqual(sum(p['cmake_options'].get('PICO_APP')=='Robot14' for p in app.profiles),2)
        self.assertEqual(app.mode_id(), 'Robot14-Debug-M2081')
        panel.build_type.set('Release')
        with patch.object(app.manager, 'start') as start:
            panel.build()
            start.assert_called_once_with('build', 'Robot14-Release-M2081')
            self.assertFalse(panel.set_members((7,)))
            self.assertIsNone(panel.worker)
        panel.build_job = None
        panel.building = False
        panel.close()
        panel = app.open_robot14()
        self.assertEqual(panel.ids, (1,8,14))
        self.assertEqual(panel.build_type.get(), 'Release')
        panel.close()
