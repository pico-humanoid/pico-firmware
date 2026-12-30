import json
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch
from test_robot14_model import info, node, accepted
import robot14_model as m
import robot14_guards as g


class GuardTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        pat = patch.object(g, 'ROOT', Path(tmp.name))
        pat.start()
        self.addCleanup(pat.stop)
        self.data = dict(g.defaults(14), stall=1.1, torque=.30)

    def arm(self):
        c = m.Controller(0)
        c.receive(info(c),0)
        c.receive(node(7),0)
        c.enable(7,10,0)
        accepted(c,m.ENABLE,7,0)
        c.receive(node(7,11),0)
        return c

    def test_persistence_and_reconnect(self):
        c = self.arm()
        g.save(7,14,self.data)
        self.assertEqual(c.profiles[7],g.defaults(14))
        c = self.arm()
        self.assertEqual(c.profiles[7],self.data)
        self.assertEqual(c.profiles[6],g.defaults(14))
        with self.assertRaises(ValueError):
            c.apply(7,[0,0,.301,0,0],.01)
        self.assertEqual(c.targets[7],m.ZERO)

    def test_legacy_firmware_keeps_its_limits_without_changing_file(self):
        custom = dict(g.defaults(14), torque=11)
        g.save(7,14,custom)
        for version in (m.C06_SIGNATURE, m.C05_SIGNATURE, m.C04_SIGNATURE, m.LEGACY_SIGNATURE):
            c = m.Controller(0)
            c.receive(info(c,signature=version),0)
            self.assertEqual(c.profiles[7],dict(custom,torque=9.5))
            self.assertEqual(c.profiles[6],g.defaults(9.5))
            c.receive(node(6),0)
            c.enable(6,10,0)
            accepted(c,m.ENABLE,6,0)
            c.receive(node(6,11),0)
            c.apply(6,[0,0,9.5,0,0],.01)
            with self.assertRaises(ValueError):
                c.apply(6,[0,0,9.501,0,0],.02)
        self.assertEqual(g.load(7,14),custom)
        self.assertEqual(self.arm().profiles[7],custom)

    def test_rated_estimate_and_feedback(self):
        c = self.arm()
        c.apply(7,[0,0,14,0,0],.01)
        self.assertEqual(c.targets[7][2],14000)
        with self.assertRaises(ValueError):
            c.apply(7,[.001,0,14,1,0],.02)
        w = c.watches[7]
        self.assertIsNone(w.observe(m.ZERO,dict(p=0,v=0,t=14),.03))
        self.assertIn('反馈力矩',w.observe(m.ZERO,dict(p=0,v=0,t=-14.001),.04))

    def test_invalid_file_blocks_enable(self):
        (g.ROOT/'id-7.json').write_text('{}')
        with self.assertRaisesRegex(ValueError,'保护配置'):
            self.arm()
        for v in (float('nan'),float('inf'),14.001,True,-1):
            with self.assertRaises(ValueError):
                g.save(7,14,dict(self.data,torque=v))

    def test_repeated_set_cannot_restart_timer(self):
        g.save(7,14,self.data)
        c = self.arm()
        for t in (0,.4,.8,1.09):
            c.receive(node(7,11),t)
            c.apply(7,[.1,0,.045,1,0],t)
            c.receive(node(7,11),t)
            self.assertFalse(c.latched)
        c.receive(node(7,11),1.11)
        self.assertIn('无有效位移',c.host_stop)
        self.assertEqual([w[3] for w in c.outbox],[m.STOP])
        self.assertFalse(c.targets)

    def test_motion_and_feedback(self):
        w = g.Watch(dict(self.data,mit_error=.1),0)
        n = dict(p=0,v=0,t=.3)
        cmd=(100,0,0,100,0)
        self.assertIsNone(w.observe(cmd,n,0))
        self.assertIsNone(w.observe(cmd,dict(n,p=.003),1))
        self.assertIsNone(w.observe(cmd,dict(n,p=.003),1.2))
        for k,v in [('p',1.001),('v',-1.1),('t',-.301)]:
            self.assertTrue(w.observe(m.ZERO,dict(n,**{k:v}),1.3))
        for vals in [(101,0,0,100,0),(1001,0,0,1,0),(0,0,-301,0,0)]:
            with self.assertRaises(ValueError):
                w.check_command(vals,n)

    def test_legacy_profile_is_migrated_only_when_saved(self):
        path = g.ROOT/'id-7.json'
        old = dict(travel=.5, error=.1, stall=1.2, speed=.9, ff=.5, effort=4., feedback=2.)
        path.write_text(json.dumps(old))
        profile = g.load(7,14)
        self.assertEqual(profile, dict(g.defaults(14),mit_speed=.9,travel=.5, mit_error=.1, csp_error=.1, stall=1.2,
                                       speed=.9, torque=.5, tolerance=.01))
        self.assertEqual(json.loads(path.read_text()),old)
        g.save(7,14,profile)
        self.assertEqual(json.loads(path.read_text()),profile)
        for key in ('ff','feedback','effort'):
            path.write_text(json.dumps(dict(old, **{key:.2})))
            self.assertEqual(g.load(7,14)['torque'],.2)
        path.write_text(json.dumps(dict(old,ff=0)))
        self.assertEqual(g.load(7,14)['torque'],0)
        for key,value in [('ff',True),('effort',15),('feedback',float('nan')),('error',-1)]:
            path.write_text(json.dumps(dict(old,**{key:value})))
            self.assertIsNone(m.Controller(0).profiles[7])

    def test_one_limit_three_checks(self):
        w = g.Watch(self.data,0)
        n = dict(p=0,v=0,t=-.30)
        w.check_command((100,0,200,1000,0),n)
        with self.assertRaisesRegex(ValueError, '前馈'):
            w.check_command((0,0,-301,0,0),n)
        with self.assertRaisesRegex(ValueError, '估算总力矩'):
            w.check_command((100,0,201,1000,0),n)
        self.assertIn('反馈力矩',w.observe(m.ZERO,dict(n,t=.301),0,csp=True))
        self.assertIsNone(w.observe(m.ZERO,n,0))

    def test_tolerance_range(self):
        for value in (0, -.001, 1.001, False, float('nan'), float('inf')):
            with self.assertRaisesRegex(ValueError,'到位容差'):
                g.save(7,14,dict(self.data,tolerance=value))

    def test_editor(self):
        import gc
        self.addCleanup(gc.collect)
        root=tk.Tk()
        self.addCleanup(root.destroy)
        win=g.editor(root,7,'RS10P',9.5)
        root.update_idletasks()
        controls=win.winfo_children()[0].winfo_children()
        entries=[x for x in controls if x.winfo_class()=='TEntry']
        self.assertEqual(len(entries),13)
        labels = [x['text'] for x in controls if x.winfo_class()=='TLabel']
        self.assertEqual([x for x in labels if '力矩' in x and len(x)<12],['力矩上限'])
        self.assertEqual(float(entries[4].get()),.01)
        for entry, value in zip(entries, [6,.9,.05,.6,.012,1.2,.8,.7,.225,.45,.65,.9]):
            entry.delete(0,'end')
            entry.insert(0,str(value))
        with patch('tkinter.messagebox.showinfo'):
            next(x for x in controls if x.winfo_class()=='TButton' and x['text']=='保存设置').invoke()
        saved = dict(g.defaults(9.5),mit_speed=.7,csp_speed=.225,velocity=.45,accel=.65,native_speed=.9,torque=6,travel=.9,mit_error=.05,csp_error=.6,tolerance=.012,stall=1.2,speed=.8)
        self.assertEqual(g.load(7,9.5),saved)
        self.assertEqual(self.arm().watches[7].limits,saved)

    def test_speed_settings_by_axis_and_old_files(self):
        custom = dict(g.defaults(14),mit_speed=1.2,csp_speed=.375,velocity=.42,accel=1.25,
                      speed=1.8,native_speed=.7)
        g.save(7,14,custom)
        self.assertEqual(g.load(7,14),custom)
        self.assertEqual(g.load(6,14),g.defaults(14))
        c=self.arm()
        self.assertIn(('speed_readback',(7,{k:custom[k] for k in g.SPEED_KEYS})),c.events)
        c.apply(7,[0,1.2,0,0,0],.01)
        with self.assertRaises(ValueError):
            c.apply(7,[0,1.201,0,0,0],.02)
        for key,value in [('accel',0),('velocity',13.001),('speed',float('inf')),('csp_speed',.1001)]:
            with self.assertRaises(ValueError):
                g.save(7,14,dict(custom,**{key:value}))
        old = {k:v for k,v in g.defaults(14).items() if k not in (*g.SPEED_KEYS,"ros_speed")}
        (g.ROOT/'id-7.json').write_text(json.dumps(dict(old,speed=.17)))
        migrated = g.load(7,14)
        self.assertEqual(migrated['native_speed'],.17)
        self.assertEqual(migrated['velocity'],.17)

    def test_speed_ack_and_legacy(self):
        for version in (m.SIGNATURE,m.C07_SIGNATURE):
            for extra in (b'',bytes(12)):
                c=m.Controller(0)
                c.receive(info(c,signature=version),0)
                c.receive(node(7),0)
                c.enable(7,10,0)
                wire=c.outbox[-1]
                if version==m.SIGNATURE:
                    self.assertEqual(m.tx_summary(wire)['speed_limits']['csp_speed'],.2)
                    c.receive((m.ACK,c.seq,123,bytes([m.ENABLE,0,7])+extra),.01)
                    self.assertTrue(c.latched)
                    self.assertIn('回读',c.host_stop)
                    self.assertFalse(c.targets)
                    self.assertEqual(c.outbox[-1][3],m.STOP)
                else:
                    self.assertEqual(wire[14:-2],bytes([7]))
                    accepted(c,m.ENABLE,7,.01)
                    self.assertFalse(c.latched)
                    self.assertEqual(c.profiles[7]['torque'],14)
