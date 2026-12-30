import unittest
import tkinter as tk
from unittest.mock import patch
from test_robot14_model import info, node, accepted, fsm
import robot14_model as m
from robot14_tuning import Robot14Panel


def telemetry(drive, active):
    kind, stamp, token, data = node(3,11 if active else 0)
    values = list(m.NODE_DATA.unpack(data))
    values[7:9] = [128+drive,3529]
    return kind, stamp, token, m.NODE_DATA.pack(*values)


class Drives(unittest.TestCase):
    def test_switch(self):
        root=tk.Tk()
        root.withdraw()
        try:
            with patch('robot14_tuning.ports',return_value=[]):
                panel=Robot14Panel(root,mask=0x007f)
            for drive in (2,5,0):
                panel.drive.set(m.DRIVES[drive])
                panel.change_drive()
                root.update_idletasks()
                self.assertEqual(panel.drive_id(),drive)
                self.assertEqual(panel.reference.get(),'0')
                self.assertEqual(bool(panel.native_fields.winfo_manager()),bool(drive))
            panel.destroy()
        finally:
            root.destroy()

    def test_legacy_and_rated_hints(self):
        root=tk.Tk()
        root.withdraw()
        try:
            with patch('robot14_tuning.ports',return_value=[]):
                panel=Robot14Panel(root,mask=0x007f)
            panel.drive.set(m.DRIVES[5])
            panel.change_drive()
            for version, small, large, torque in ((m.C06_SIGNATURE,'0.50','0.55',9.5),
                                                   (m.SIGNATURE,'4.70','5.30',14)):
                panel.event('info',dict(signature=version,uid='test'))
                for mid,current in ((1,small),(7,large)):
                    panel.motor.set(str(mid))
                    self.assertIn(current+' A',panel.ref_hint['text'])
                    self.assertIn('0.20 rad/s',panel.ref_hint['text'])
                    self.assertEqual(float(panel.torque_scale['to']),5 if mid==1 else torque)
            panel.destroy()
        finally:
            root.destroy()

    def test_native_requires_stationary_and_disarm_before_damping(self):
        for drive in (2, 5):
            c=m.Controller(0)
            for frame in (info(c), fsm(m.DEBUG), telemetry(0,False)):
                c.receive(frame,0)
            c.nodes[3]['v']=.2
            with self.assertRaises(ValueError):
                c.enable(3,3,0,drive)
            c.nodes[3]['v']=0
            c.enable(3,3,0,drive)
            accepted(c,m.ENABLE,3,.001)
            c.health_rx=.001
            with self.assertRaisesRegex(ValueError,'零力矩待机'):
                c.request_mode(m.DAMPING,.002)
            self.assertIn(3,c.native)

    def test_release_in_original_leg_panel(self):
        from unittest.mock import Mock
        root=tk.Tk()
        root.withdraw()
        try:
            build=Mock()
            with patch('robot14_tuning.ports',return_value=[]):
                panel=Robot14Panel(root,mask=0x007f,on_build=build)
            panel.build_type.set('Release')
            panel.build_button.invoke()
            build.assert_called_once_with('Robot14-Release-M007F','build')
            self.assertIsNone(panel.worker)
            panel.destroy()
        finally:
            root.destroy()

    def test_wire(self):
        for drive in (2,5):
            c=m.Controller(0)
            for x in (info(c),fsm(),node(3)): c.receive(x,0)
            with self.assertRaises(ValueError): c.enable(3,3,0,drive)
            c.receive(telemetry(0,False),0)
            c.enable(3,3,0,drive)
            self.assertEqual(c.outbox[-1][14:-2],bytes([3,drive])+m.guards.speed_payload(c.profiles[3]))
            accepted(c,m.ENABLE,3,.001)
            c.step(.005)
            self.assertEqual(c.outbox[-1][14:-2],bytes([3,drive,0,0]))
            c.receive(telemetry(drive,True),.01)
            self.assertFalse(c.latched)
            with self.assertRaises(ValueError): c.apply(3,[0]*5,.01)
            with self.assertRaises(ValueError): c.apply_drive(3,drive,1,.01)
            c.apply_drive(3,drive,.02,.01)
            c.step(.02)
            self.assertEqual(c.outbox[-1][3],m.DRIVE_SET)
            self.assertEqual(c.outbox[-1][14:-2],bytes([3,drive,20,0]))
            self.assertEqual(m.tx_summary(c.outbox[-1])['drive'],m.DRIVES[drive])
            c.stop('test')
            self.assertFalse(c.native)
