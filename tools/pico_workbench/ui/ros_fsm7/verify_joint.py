"""ROS 2 integration with a virtual Robot14. Never opens a serial port."""
import json
import time
import struct
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from bridge import Bridge, String, JointState, m
from mock import Mock


class Peer(Mock):
    def __init__(self, mask):
        super().__init__(mask)
        self.frames = []
        self.period = .016
        self.cursor = 0
        self.due = self.health_due = 0

    def write(self, wire):
        result = super().write(wire)
        if wire[3]==m.SET:
            self.frames.append((time.monotonic(),len(wire),dict(self.targets)))
        return result

    def read(self, size):
        if len(self.ids)<=7:
            return super().read(size)
        now = time.monotonic()
        if self.online and now>=self.due:
            self.due = max(self.due+self.period, now+self.period*.5)
            stamp = int(now*1000)&0xffffffff
            if now>=self.health_due:
                self.health_due = now+.2
                self.send(m.STATE,m.STATE_DATA.pack(stamp,self.mode==4,0,*([0]*22)))
                self.send(m.FSM,m.FSM_DATA.pack(self.mode,self.mode,0,self.mode==4,
                                              self.mask,self.mask,self.mode==1))
                self.send(m.KD_REPORT,struct.pack('<H',self.kd))
            rows = bytearray()
            for _ in range(3):
                i = self.ids[self.cursor]
                self.cursor = (self.cursor+1)%len(self.ids)
                active = i in self.targets
                rows.extend(m.NODE_DATA.pack(i,m.topology(i)[0],m.topology(i)[1]=='RS10P',
                    11 if active else 0,15 if active else 7,0,0,128,0,0,0,250,
                    *self.targets.get(i,m.ZERO),0,0,0,0,0))
            self.send(m.NODES,bytes(rows),stamp)
        data = bytes(self.rx[:size])
        del self.rx[:size]
        return data


class JointTest(unittest.TestCase):
    def start(self, mask=0x3fff):
        self.dev = Peer(mask)
        b = self.b = Bridge(self.dev,'sim',mask)
        client = self.client = rclpy.create_node('joint_verify')
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(b)
        self.ex.add_node(client)
        self.addCleanup(self.close)
        self.pub = client.create_publisher(String,b.prefix+'/joint_command',5)
        self.old = client.create_publisher(String,b.prefix+'/command',5)
        self.states = []
        self.joints = []
        client.create_subscription(String,b.prefix+'/joint_status',
            lambda msg:self.states.append(json.loads(msg.data)),5)
        client.create_subscription(JointState,b.prefix+'/joint_states',
            lambda msg:self.joints.append(time.monotonic()),5)
        self.wait(lambda:self.states and self.joints and self.pub.get_subscription_count()
                  and self.old.get_subscription_count() and b.valid(time.monotonic()))
        self.rows = [[i/1000,0,0,.1,0] for i in b.ids]

    def close(self):
        self.b.shutdown_link()
        self.ex.shutdown()
        self.client.destroy_node()
        self.b.destroy_node()

    def wait(self, fn, hold=False):
        end = time.monotonic()+2
        next_hold = time.monotonic()+.035
        while not fn():
            self.ex.spin_once(timeout_sec=.002)
            if hold and time.monotonic()>=next_hold:
                self.send('hold')
                next_hold += .035
            self.assertLess(time.monotonic(),end,(self.b.group.note,self.b.note,self.states[-1:]))

    def send(self, op, **kw):
        data = dict(session=self.b.session,ns=time.time_ns(),client='policy',op=op,ids=self.b.ids)
        data.update(kw)
        self.pub.publish(String(data=json.dumps(data)))

    def arm(self):
        self.send('enable',duration=5)
        self.wait(lambda:self.states[-1]['ready'],True)
        self.assertEqual(len(self.b.speed_readbacks),len(self.b.ids))

    def stream(self):
        self.start()
        self.arm()
        start = time.monotonic()
        due = start
        while time.monotonic()-start<1.2:
            if time.monotonic()>=due:
                self.send('target',values=self.rows)
                due += .010
            self.ex.spin_once(timeout_sec=.001)
        self.assertTrue(self.b.group.tracking,self.b.group.note)
        frames = [row for row in self.dev.frames if row[0]>start+.1]
        joints = [t for t in self.joints if t>start+.1]
        for t,size,vals in frames:
            self.assertEqual(size,158)
            self.assertEqual(vals,{i:(i,0,0,100,0) for i in self.b.ids})
        hz = (len(frames)-1)/(frames[-1][0]-frames[0][0])
        jhz = (len(joints)-1)/(joints[-1]-joints[0])
        print(f'virtual 115200: SET {hz:.1f} Hz, complete JointState {jhz:.1f} Hz',flush=True)
        self.assertGreater(hz,50)
        self.assertGreater(jhz,9)
        self.send('standby')
        self.wait(lambda:not self.b.core.owns and self.dev.mode==1)
        self.assertFalse(self.b.core.latched)

    def test_default(self):
        self.stream()

    def test_atomic_rejection(self):
        self.start()
        self.arm()
        self.rows[-1][0]=.101
        self.send('target',values=self.rows)
        self.wait(lambda:self.dev.mode==4)
        self.assertIn('ID 14',self.b.group.note)
        self.assertTrue(all(v==m.ZERO for _,_,frame in self.dev.frames for v in frame.values()))

    def test_no_cross_renewal(self):
        self.start(mask=11)
        self.arm()
        self.send('target',values=self.rows)
        self.wait(lambda:self.b.group.tracking)
        self.send('hold',client='other')
        self.old.publish(String(data=json.dumps(dict(op='hold',session=self.b.session,ns=time.time_ns()))))
        self.wait(lambda:self.dev.mode==4)
        self.assertIn('续约超时',self.b.group.note)

    def test_wrong_ids_and_session(self):
        self.start(mask=11)
        self.send('enable',duration=5,session='wrong')
        self.send('enable',duration=5,ids=[1,4,2])
        self.wait(lambda:'ID' in self.b.group.note)
        self.assertFalse(self.dev.targets)
        self.arm()
        self.send('target',values=self.rows,ns=time.time_ns()-500000000)
        self.wait(lambda:self.dev.mode==4)
        self.assertIn('过期',self.b.group.note)

    def test_no_read_subscription(self):
        b = Bridge(Mock(), 'read')
        try:
            self.assertIsNone(b.group.pub)
            self.assertFalse(any(s.topic_name.endswith('/joint_command') for s in b.subscriptions))
        finally:
            b.shutdown_link()
            b.destroy_node()

    def test_stop_and_mixed_buses(self):
        self.start(mask=0x2081)
        self.arm()
        self.send('target',values=self.rows)
        self.wait(lambda:self.dev.targets.get(14)==(14,0,0,100,0))
        self.assertEqual(sorted(self.dev.targets),[1,8,14])
        self.send('stop')
        self.wait(lambda:self.dev.mode==4)
        self.assertFalse(self.b.group.owner)

    def test_rejected_enable(self):
        self.start(mask=11)
        self.dev.rejected = True
        self.send('enable',duration=5)
        self.wait(lambda:self.dev.mode==4)
        self.assertFalse(self.dev.targets or self.b.group.owner)

    def test_old_owner(self):
        self.start(mask=11)
        self.old.publish(String(data=json.dumps(dict(op='enable',id=1,session=self.b.session,ns=time.time_ns()))))
        self.wait(lambda:self.dev.targets.get(1)==m.ZERO)
        self.send('enable',duration=5)
        self.wait(lambda:'待机' in self.b.group.note)
        self.assertEqual(self.b.active,1)
        self.assertFalse(self.b.group.owner)
        self.assertEqual(set(self.dev.targets),{1})

    def test_old_standby(self):
        self.start(mask=11)
        self.arm()
        self.old.publish(String(data=json.dumps(dict(op='standby',session=self.b.session,ns=time.time_ns()))))
        self.wait(lambda:not self.b.core.owns and self.dev.mode==1)
        self.assertFalse(self.b.group.owner)


if __name__=='__main__':
    rclpy.init(args=[])
    try:
        unittest.main()
    finally:
        rclpy.try_shutdown()
