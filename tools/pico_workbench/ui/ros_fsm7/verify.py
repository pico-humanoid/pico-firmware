import os
import pty
import time
import json
import unittest
import tkinter as tk
import rclpy
from rclpy.executors import SingleThreadedExecutor
from main import Panel
from bridge import Bridge, m, String, JointState, serial_port
from mock import Mock
from monitor import Monitor, SOURCES


class Tests(unittest.TestCase):
    group = 7
    ids = tuple(range(1, 8))
    excluded = 8
    mask = 0x007f

    def setUp(self):
        self.dev = Mock(self.mask)
        self.bridge = Bridge(self.dev,'sim',self.mask)
        self.prefix = '/pico/robot14/sim'
        self.client = rclpy.create_node(f'fsm{self.group}_verify')
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.bridge)
        self.ex.add_node(self.client)
        self.pub = self.client.create_publisher(String,self.prefix+'/command',10)
        self.states = []
        self.joints = []
        self.client.create_subscription(String,self.prefix+'/status',lambda msg:self.states.append(json.loads(msg.data)),5)
        self.client.create_subscription(JointState,self.prefix+'/joint_states',self.joints.append,5)
        self.c = self.bridge.core
        self.wait(lambda:self.pub.get_subscription_count() and self.states and self.states[-1]['ready'] and self.joints)
        self.assertEqual(self.joints[-1].name,[f'can{m.topology(i)[0]}_id{i}' for i in self.ids])

    def tearDown(self):
        self.bridge.shutdown_link()
        self.ex.shutdown()
        self.client.destroy_node()
        self.bridge.destroy_node()

    def wait(self,condition):
        end = time.monotonic()+2
        while not condition():
            self.ex.spin_once(timeout_sec=.005)
            self.assertLess(time.monotonic(),end,self.bridge.note)

    def cmd(self,op,**kw):
        self.pub.publish(String(data=json.dumps(dict(session=self.bridge.session,ns=time.time_ns(),op=op,**kw))))

    def test_modes(self):
        self.cmd('kd',milli=350)
        self.wait(lambda:self.bridge.kd==350 and not self.c.kd_request)
        self.cmd('damping')
        self.wait(lambda:self.c.damping and self.c.fsm['state']=='DAMPING')
        self.cmd('hold')
        self.cmd('standby')
        self.wait(lambda:self.c.fsm['stopped'] and not self.c.owns)
        self.assertFalse(self.c.latched)

    def test_motion(self):
        for i in self.ids:
            self.cmd('enable',id=i)
            self.wait(lambda:self.c.nodes[i]['phase']=='ACTIVE')
            self.cmd('target',id=i,values=[.02,.01,.1,.5,.2])
            self.wait(lambda:self.c.nodes[i]['target']==(20,10,100,500,200))
            self.cmd('standby')
            self.wait(lambda:self.c.fsm['stopped'] and not self.c.owns and self.c.nodes[i]['phase']=='IDLE')

    def test_rc_takeover_at_ros_deadline(self):
        self.cmd('enable',id=1)
        self.wait(lambda:self.c.nodes[1]['phase']=='ACTIVE')
        self.dev.mode=m.DAMPING
        self.dev.targets.clear()
        self.dev.send(m.ACK,bytes([m.SET,m.ACK_RETIRED,0]))
        self.bridge.deadline=time.monotonic()-1
        self.bridge.exchange()
        self.assertIsNone(self.bridge.active)
        self.assertFalse(self.c.owns or self.c.latched)
        self.assertEqual(self.dev.mode,m.DAMPING)

    def test_lease(self):
        self.cmd('enable',id=1)
        self.wait(lambda:self.c.nodes[1]['phase']=='ACTIVE')
        self.cmd('target',id=1,values=[0,0,.1,0,0])
        self.wait(lambda:self.dev.targets.get(1)==(0,0,100,0,0))
        self.wait(lambda:self.dev.mode==4)
        self.assertFalse(self.dev.targets)

    def test_bus_off(self):
        self.cmd('damping')
        self.wait(lambda:self.c.damping)
        self.dev.busoff = True
        self.wait(lambda:self.dev.mode==4)

    def test_rejected(self):
        self.dev.rejected = True
        self.cmd('damping')
        self.wait(lambda:'拒绝' in self.bridge.note)
        self.assertEqual(self.dev.mode,1)

    def test_expiry(self):
        self.cmd('enable',id=2)
        self.wait(lambda:self.c.nodes[2]['phase']=='ACTIVE')
        self.c.deadlines[2] = time.monotonic()-.01
        self.wait(lambda:not self.c.owns and self.c.nodes[2]['phase']=='IDLE')
        self.assertFalse(self.bridge.active)
        self.assertFalse(self.c.latched)
        self.assertFalse(self.dev.targets)

    def test_old_command(self):
        self.pub.publish(String(data=json.dumps(dict(session=self.bridge.session,ns=time.time_ns()-500000000,op='damping'))))
        self.wait(lambda:'过期' in self.bridge.note)
        self.assertEqual(self.dev.mode,1)

    def test_close(self):
        self.cmd('damping')
        self.wait(lambda:self.c.damping)
        self.bridge.shutdown_link()
        self.assertEqual(self.dev.mode,4)

    def test_limits(self):
        self.cmd('enable',id=self.excluded)
        self.wait(lambda:'ID' in self.bridge.note)
        self.assertFalse(self.dev.targets)
        self.cmd('enable',id=4)
        self.wait(lambda:self.c.nodes[4]['phase']=='ACTIVE')
        self.cmd('target',id=4,values=[1,0,0,1,0])
        self.wait(lambda:self.dev.mode==4)

    def test_ui(self):
        root = tk.Tk()
        root.withdraw()
        try:
            panel = Panel(root,self.client,self.prefix,'sim',self.mask,self.bridge.session)
            panel.update(String(data=json.dumps(dict(session='another-bridge',active=1))))
            self.assertFalse(panel.data)
            def ready():
                root.update()
                return len(panel.tree.get_children())==len(self.ids)
            self.wait(ready)
            panel.send('damping')
            self.wait(lambda:self.c.damping)
            panel.send('stop')
            self.wait(lambda:self.dev.mode==4)
        finally:
            panel.close()
            root.destroy()

    def test_serial(self):
        master,slave = pty.openpty()
        port = serial_port(os.ttyname(slave))
        b = Bridge(port,'read',self.mask)
        try:
            b.tick()
            self.dev.write(os.read(master,4096))
            os.write(master,self.dev.read(4096))
            time.sleep(.01)
            b.tick()
            self.assertTrue(b.valid(time.monotonic()))
            self.assertEqual(m.Parser().feed(os.read(master,4096))[0][0],m.PING)
            os.close(master)
            with self.assertRaises(OSError):
                b.tick()
        finally:
            b.shutdown_link()
            b.destroy_node()
            os.close(slave)



    def test_position_feedback_windows(self):
        # Keep the isolated sim topics and in-memory transport. Exercise the
        # control-mode status path with a stationary virtual motor.
        self.assertIsInstance(self.dev, Mock)
        self.bridge.mode = 'control'
        root = tk.Tk()
        root.withdraw()
        win = tk.Toplevel(root)
        win.withdraw()
        panel = Panel(root, self.client, self.prefix, 'control', self.mask, self.bridge.session)
        monitor = Monitor(win, self.client, self.prefix)
        try:
            self.wait(lambda:monitor.counts['status'] and panel.data.get('ready'))
            panel.send('enable', id=1)
            def enabled():
                root.update()
                return panel.data.get('active') == 1 and panel.data['nodes'][0]['phase']=='ACTIVE'
            self.wait(enabled)
            panel.stream = dict(id=1, values=[.015, 0, 0, 5, .8])
            def detected():
                root.update()
                monitor.render()
                return '未跟上' in panel.note.get() and '未跟上' in monitor.summary.cget('text')
            self.wait(detected)
            self.assertEqual(panel.data['position_tracking']['error_mrad'], 15)
            self.assertEqual(panel.data['position_tracking']['tolerance_rad'], .01)
            panel.stream = dict(id=1, values=[.006, 0, 0, 5, .8])
            def in_band():
                root.update()
                monitor.render()
                return '已到位' in panel.note.get() and '已到位' in monitor.summary.cget('text')
            self.wait(in_band)
            self.assertTrue(panel.data['position_tracking']['settled'])
            panel.send('standby')
            self.wait(lambda:panel.data['fsm']['stopped'] and not panel.data['position_tracking'])
            self.assertNotIn('未跟上', panel.note.get())
        finally:
            panel.close()
            monitor.close()
            root.destroy()

    def test_wrong_profile(self):
        self.assertEqual(self.bridge.mask, m.member_mask(self.ids))
        self.assertEqual(self.c.nodes[5]['model'], 'RS10P')
        self.dev.mask = 0x003F
        self.dev.next = 0
        with self.assertRaisesRegex(RuntimeError, 'Robot14'):
            self.bridge.tick()

    def test_monitor(self):
        root = tk.Tk()
        root.withdraw()
        observer = rclpy.create_node('verify_observer')
        self.ex.add_node(observer)
        monitor = Monitor(root,observer,self.prefix)
        try:
            self.wait(lambda:monitor.counts['status'] and monitor.counts['joint_states']
                      and self.pub.get_subscription_count()>=2)
            self.cmd('kd',milli=250)
            self.wait(lambda:monitor.counts['command'] and self.bridge.kd==250)
            monitor.render()
            self.assertEqual(monitor.snapshot['command'][1]['op'],'kd')
            self.assertNotIn('session',monitor.snapshot['status'][1])
            self.assertIn('can2_id5',monitor.snapshot['joint_states'][1]['name'])
            monitor.pause()
            old = monitor.snapshot['status']
            self.wait(lambda:monitor.latest['status']!=old)
            self.assertEqual(monitor.snapshot['status'],old)
            monitor.pause()
            monitor.source.current(list(SOURCES.values()).index('/pico/robot14'))
            monitor.switch()
            self.assertFalse(monitor.snapshot)
            self.assertEqual(monitor.counts['command'],0)
            self.assertEqual(self.bridge.count_publishers(self.prefix+'/command'),1)
        finally:
            monitor.close()
            root.destroy()
            self.ex.remove_node(observer)
            observer.destroy_node()


class WholeRobot(Tests):
    group = 14
    mask = 0x3fff
    ids = tuple(range(1, 15))
    excluded = 15


class MixedBuses(WholeRobot):
    ids = (1, 2, 4, 5, 8, 14)
    mask = m.member_mask(ids)
    excluded = 3


if __name__=='__main__':
    rclpy.init(args=[])
    try:
        unittest.main()
    finally:
        rclpy.try_shutdown()
