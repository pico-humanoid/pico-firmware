"""Desktop + real DDS + a virtual tty, isolated from hardware. Run in a test ROS domain."""
import os
import json
import select
import time
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch

import rclpy
from mock import Mock, m
from monitor import Monitor
import robot14_faults as diag
import robot14_tuning as gui


class Diagnostics(unittest.TestCase):
    def test_repeated_fault(self):
        c = m.Controller(0)
        c.token = 9
        data = bytes([1,5,5,12,0,0,0,0,12,0])
        journal = diag.Journal(None)
        for j in range(3):
            c.receive((m.STOP_DEBUG, 0, 9, data), 0)
            f = diag.describe(c)
            self.assertIn('磁编码器故障', f['summary'])
            self.assertIn('过温', f['summary'])
            self.assertEqual(journal.change(f) is not None, j==0)
        self.assertEqual(len(c.events),1)
        self.assertIsNotNone(journal.change(None))
        self.assertIsNotNone(journal.change(f))

    def test_missing(self):
        c = m.Controller(0)
        c.token = 9
        c.receive((m.FSM,0,9,m.FSM_DATA.pack(4,4,0,2,127,63,0)),0)
        f = diag.describe(c)
        self.assertEqual(f['missing'],[7])
        self.assertIn('自检超时',f['summary'])
        c.receive((m.STOP_DEBUG,0,9,bytes([1,9,2,0,0,0,0,0,0,0])),0)
        self.assertIn('CAN2',diag.describe(c)['summary'])
        c.receive((m.STOP_DEBUG,0,9,bytes([2,9,4,0,0,0,0,0,0,0])),0)
        self.assertIn('估算力矩超限',diag.describe(c)['summary'])

    def test_desktop(self):
        self.exercise_desktop(7, 127)

    def test_desktop_mixed(self):
        self.exercise_desktop(14, 0x2090)

    def exercise_desktop(self, group, mask):
        master, slave = os.openpty()
        dev = Mock(mask)
        parser = m.Parser()
        sent = []
        root = tk.Tk()
        root.withdraw()
        node = rclpy.create_node('test_monitor')
        win = tk.Toplevel(root)
        win.withdraw()
        monitor = Monitor(win,node,'/pico/robot14')
        temp = tempfile.TemporaryDirectory()
        config = patch.object(m.guards,'ROOT',Path(temp.name)/'profiles')
        config.start()
        self.addCleanup(config.stop)
        mid = dev.ids[0]
        cap = m.torque_limit(mid)
        m.guards.save(mid,cap,dict(m.guards.defaults(cap),tolerance=.012,torque=1.2))
        port = dict(device=os.ttyname(slave),name='virtual',kind='board')
        with patch.object(gui,'ports',return_value=[port]), patch.object(gui,'LOGS',Path(temp.name)):
            panel = gui.Robot14Panel(root,mask=mask)
            panel.window.withdraw()
            self.assertEqual(panel.ports,[port])
            panel.connect()
        worker = panel.worker

        def spin(condition, seconds=6):
            deadline = time.monotonic()+seconds
            while not condition():
                if select.select([master], [], [], 0)[0]:
                    for frame in parser.feed(os.read(master,4096)):
                        sent.append(frame[0])
                        dev.write(m.packet(*frame))
                raw = dev.read(4096)
                if raw:
                    os.write(master,raw)
                root.update()
                rclpy.spin_once(node, timeout_sec=.002)
                if time.monotonic()>deadline:
                    self.fail((panel.status.get(), panel.ros_text.get(), monitor.counts))
        try:
            spin(lambda:monitor.counts['joint_states']>=5 and monitor.counts['status'] and len(panel.nodes)==len(dev.ids))
            self.assertEqual(set(sent), {m.HELLO,m.PING})
            self.assertEqual(monitor.latest['status'][1]['mode'],'desktop')
            self.assertEqual(monitor.latest['joint_states'][1]['name'][-1],'can2_id7' if group==7 else 'can3_id14')
            self.assertEqual(node.count_subscribers('/pico/robot14/command'),1) # only monitor
            worker.submit('kd',350)
            spin(lambda:panel.kd_milli==350 and monitor.counts['local_command'])
            self.assertEqual(monitor.latest['local_command'][1]['kd'],.35)
            worker.submit('enable', mid, 5)
            spin(lambda:panel.nodes[mid]['phase']=='ACTIVE')
            worker.submit('apply',mid,(.011,0,0,1,0))
            def at_target():
                status = monitor.latest['status'][1].get('position_tracking') or {}
                return status.get('settled') and '已到位' in panel.limits_label['text']
            spin(at_target)
            self.assertEqual(monitor.latest['status'][1]['position_tracking']['tolerance_rad'],.012)
            self.assertIn('1.2 Nm',panel.limits_label['text'])
            worker.submit('mode',m.STANDBY)
            spin(lambda:panel.nodes[mid]['phase']=='IDLE' and not monitor.latest['status'][1]['position_tracking'])
            dev.mode=4
            for _ in range(3):
                dev.send(m.STOP_DEBUG, bytes([1,5,5,12,0,0,0,0,8,0]))
            spin(lambda:monitor.counts['faults'] and '磁编码器故障' in panel.status.get()
                 and '磁编码器故障' in monitor.notice.get())
            self.assertIn('ID 5',panel.status.get())
            rows = (panel.folder/'faults.jsonl').read_text().splitlines()
            self.assertEqual(json.loads(rows[-1])['stop_code'],5)
            print('ROS 2',monitor.counts, panel.status.get())
            panel.disconnect()
            spin(lambda:not worker.thread.is_alive() and not worker.relay.thread.is_alive())
            spin(lambda:node.count_publishers('/pico/robot14/status')==0)
        finally:
            worker.close()
            worker.thread.join(2)
            if worker.relay:
                worker.relay.thread.join(3)
            monitor.close()
            panel.destroy()
            node.destroy_node()
            root.destroy()
            os.close(slave)
            os.close(master)
            temp.cleanup()


if __name__=='__main__':
    if os.getenv('ROS_DOMAIN_ID','0') in ('0','92'):
        raise RuntimeError('Use an isolated test domain')
    rclpy.init(args=[])
    try:
        unittest.main()
    finally:
        rclpy.try_shutdown()
