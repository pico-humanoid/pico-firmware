"""GUI to ROS 2 to virtual MCU only. No serial device is opened."""
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from bridge import Bridge, m, String
from mock import Mock
from unified import UnifiedPanel


class DesktopTest(unittest.TestCase):
    def test_control(self):
        rclpy.init(args=[])
        ex = SingleThreadedExecutor()
        dev = Mock(0x000b)
        bridge = Bridge(dev,'sim',dev.mask)
        client = rclpy.create_node('unified_test')
        ex.add_node(bridge)
        ex.add_node(client)
        p = UnifiedPanel(bridge,client,ex)
        p.window.withdraw()
        w = p.worker
        states, commands = [], []
        client.create_subscription(String,bridge.prefix+'/status',
                                   lambda msg:states.append(json.loads(msg.data)),5)
        client.create_subscription(String,bridge.prefix+'/command',
                                   lambda msg:commands.append(json.loads(msg.data)),10)
        pub = client.create_publisher(String,bridge.prefix+'/command',10)

        def send(op, **kw):
            pub.publish(String(data=json.dumps(dict(session=bridge.session,
                        ns=time.time_ns(),op=op,**kw))))

        def wait(condition):
            end = time.monotonic()+3
            while not condition():
                p.window.update()
                time.sleep(.004)
                self.assertLess(time.monotonic(),end,(bridge.note,p.status.get()))

        try:
            with tempfile.TemporaryDirectory() as folder, patch('unified.LOGS',Path(folder)), \
                    patch('robot14_tuning.messagebox.askyesno',return_value=True):
                w.thread.start()
                wait(lambda:p.connected and len(p.nodes)==3 and w.last_status)
                p.toggle_recording()
                wait(lambda:p.recording)
                wait(lambda:pub.get_subscription_count()>=2 and w.pub.get_subscription_count())
                self.assertEqual(tuple(p.drive_combo['values']),('MIT',))
                self.assertFalse(p.enable_all_button.winfo_manager())
                p.enable()
                wait(lambda:p.nodes[1]['phase']=='ACTIVE' and w.owned)
                wait(lambda:any(c['op']=='hold' for c in commands))
                self.assertIn(1,p.speed_readbacks)
                for entry,v in zip(p.values,(.02,0,0,.1,0)):
                    entry.set(str(v))
                p.apply()
                wait(lambda:dev.targets.get(1)==(20,0,0,100,0))
                until = time.monotonic()+.24
                wait(lambda:time.monotonic()>until)
                self.assertEqual(dev.targets[1],(20,0,0,100,0))
                self.assertGreater(sum(c['op']=='target' for c in commands),2)
                p.disable()
                wait(lambda:not bridge.core.owns and p.nodes[1]['phase']=='IDLE')
                self.assertTrue(any(c['op']=='standby' for c in commands))
                send('enable',id=1)
                wait(lambda:bridge.active==1 and dev.targets.get(1)==m.ZERO)
                self.assertFalse(w.owned)
                count=len(commands)
                w.submit('apply',1,(.02,0,0,.1,0))
                wait(lambda:dev.mode==4)
                self.assertFalse(dev.targets)
                self.assertEqual(len(commands),count)
                for cmd in commands:
                    self.assertIn(cmd['op'],('enable','target','hold','standby'))
                    self.assertEqual(set(cmd),{'op','ns','session'} |
                        {'enable':{'id'},'target':{'id','values'}}.get(cmd['op'],set()))
                self.assertTrue(states)
                expected = set('session mode ready fsm signature latched health kd nodes active note fault bad position_tracking speed_readbacks mit_limits torque_limits'.split())
                self.assertTrue(all(set(state)==expected for state in states))
                p.disconnect()
                wait(lambda:not p.connected and not p.busy())
                self.assertTrue((p.folder/'nodes.csv').stat().st_size>300)
                with patch('robot14_tuning.filedialog.asksaveasfilename',return_value=folder+'/test.csv'):
                    p.export_csv()
                self.assertEqual((p.folder/'nodes.csv').read_bytes(),Path(folder,'test.csv').read_bytes())
        finally:
            w.close()
            w.thread.join()
            p.destroy()
            ex.shutdown()
            client.destroy_node()
            bridge.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    unittest.main()
