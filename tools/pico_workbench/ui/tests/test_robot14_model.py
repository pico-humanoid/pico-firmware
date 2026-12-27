import contextlib
import json
import math
from pathlib import Path
import queue
import random
import shutil
import struct
import subprocess
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import robot14_model as r


def info(core, token=123, signature=r.SIGNATURE):
    return (r.INFO, 0, token, r.INFO_DATA.pack(core.nonce, bytes(range(1,13)), 160000000, signature, 100, 200))


def node(mid=1, phase=0, command=r.ZERO, stamp=100):
    bus, model = r.topology(mid)
    return (r.NODE, stamp, 123, r.NODE_DATA.pack(mid,bus,0 if model=='RS00' else 1,phase,
             7|(8 if phase==11 else 0),2 if phase==11 else 0,0,0,
             0,0,0,250,*command,0,0,0,0,0))


def state(latched=0):
    return (r.STATE, 100, 123, r.STATE_DATA.pack(100,latched,0,*([0]*22)))


def fsm(mode=r.STANDBY, dest=None, stopped=False, rc=False, members=127):
    dest = mode if dest is None else dest
    return (r.FSM, 100, 123, r.FSM_DATA.pack(mode,dest,int(mode!=dest),0,members,members,stopped | (rc << 1)))


def accepted(core, kind, mid, now):
    seq = next(s for s,req in core.pending.items() if req[:2]==(kind,mid))
    core.receive((r.ACK,seq,123,bytes((kind,0,mid))),now)


class CodecTests(unittest.TestCase):
    def test_activity_wrap_missing_samples_and_sync_loss(self):
        start = dict(stamp=0xffffff00, idle=0xffffff00, rx=0, tx=4000, gaps=1, invalid=3, flags=0)
        end = dict(start, stamp=744, idle=7744, rx=15000, tx=21000)
        window = r.activity_window(start, end)
        self.assertEqual((window['mean'], window['tx'], window['rx']), (80, 42.5, 37.5))
        self.assertEqual(window['samples'], 40000)
        self.assertEqual(r.activity_window(start, dict(end, flags=2)), window)
        self.assertEqual(r.activity_window(start, dict(end, idle=39744, tx=4000, rx=0))['mean'], 0)
        for bad in (None, start, dict(start, stamp=744), dict(end, invalid=4), dict(end, gaps=2),
                    dict(end, flags=1), dict(end, rx=0), dict(end, tx=3)):
            self.assertIsNone(r.activity_window(start, bad))

    def test_can2_window(self):
        start = dict(stamp=0xffffff00, can=[(), (0xffffff00, 1000)])
        end = dict(stamp=744, can=[(), (2544, 3800)])
        tx, rx, load = r.can_window(start, end, True)
        self.assertEqual((tx, rx), (2800, 2800))
        self.assertIn('80.8%', load)
        self.assertIn('73.4–89.6%', r.can_window(start, end, False)[2])
        self.assertIsNone(r.can_window(start, start, True))
        self.assertIsNone(r.can_window(end, dict(stamp=944, can=[(), (0, 0)]), True))

    def test_can2_measurements_match_idle_and_zero_target_windows(self):
        # A one-second sample from the idle run, separate from enabled estimates.
        first = dict(stamp=8320, idle=314648, rx=9317, tx=9672, gaps=0, invalid=0, flags=0)
        last = dict(first, stamp=9320, idle=352475, rx=10438, tx=10832)
        measured = r.activity_window(first, last)
        self.assertEqual(measured['samples'], 40108)
        self.assertAlmostEqual(measured['mean'], 5.687, places=3)
        start = dict(stamp=0, can=[(), (0, 0)])
        end = dict(stamp=1000, can=[(), (2765, 2765)])
        self.assertIn('79.8%', r.can_window(start, end, True)[2])

    def test_can2_sample_matching_wrap_reset_and_rate_change(self):
        fsm7 = dict(state='DEBUG_RESERVED', pending=False, members=0x7f)
        nodes = {i: r.decode_node(node(i, 11)[3], 0, 0) for i in range(1, 8)}
        def sample(stamp, count, hz=395):
            rate = dict(stamp=stamp, hz=hz, rx=[count] * 7)
            return r.can_sample(dict(stamp=stamp), rate, None, fsm7, nodes, 0)

        start = sample(0xffffff00, 0xffffff00)
        end = sample(744, 139)
        self.assertTrue(end.neutral)
        self.assertEqual(end.feedback_hz(start), [395] * 7)
        self.assertIsNone(sample(944, 0).feedback_hz(end))
        self.assertIsNone(sample(944, 219, 400).feedback_hz(end))
        stale = r.can_sample(dict(stamp=944), end.rate, dict(stamp=744), fsm7, nodes, 0)
        self.assertIsNone(stale.rate)
        self.assertIsNone(stale.activity)
        self.assertFalse(stale.neutral)

    def test_crc(self):
        self.assertEqual(r.crc(b'123456789'),0x29b1)

    def test_fragment_resync_and_crc(self):
        wire=r.packet(r.PING,3,10)
        p=r.Parser()
        self.assertEqual(p.feed(b'noise'+wire[:4],0),[])
        self.assertEqual(p.feed(wire[4:],.01),[(r.PING,3,10,b'')])
        broken=bytearray(wire);broken[-1]^=1
        self.assertEqual(p.feed(broken+wire,.02),[(r.PING,3,10,b'')])
        self.assertGreater(p.bad,0)

    def test_timeout_oversize_random(self):
        p=r.Parser();w=r.packet(r.PING)
        p.feed(w[:8],0)
        self.assertEqual(p.feed(w[8:],.06),[])
        oversize=bytearray(w);oversize[4:6]=b'\xff\xff'
        self.assertEqual(p.feed(bytes(oversize)+w,.07),[(r.PING,0,0,b'')])
        rng=random.Random(42)
        p.feed(bytes(rng.randrange(256) for _ in range(10000)),.08)
        self.assertLess(len(p.buffer),176)
        with self.assertRaises(ValueError): r.packet(r.SET,data=b'x'*161)

    def test_topology(self):
        self.assertEqual([r.topology(i) for i in (1,3,4,7,8,10,11,14)],
                         [(2,'RS00'),(2,'RS00'),(2,'RS10P'),(2,'RS10P'),(3,'RS00'),(3,'RS00'),(3,'RS10P'),(3,'RS10P')])
        for i in (0,15):
            with self.assertRaises(ValueError):r.topology(i)

    def test_target_and_batch(self):
        self.assertEqual(r.target([12.57,-1,1,5,1]),(12570,-1000,1000,5000,1000))
        for v in ([math.nan,0,0,0,0],[0,0,0,6,0],[0,2,0,0,0],[0,0,0,-1,0]):
            with self.assertRaises(ValueError):r.target(v)
        b=r.batch({i:r.ZERO for i in range(1,15)})
        self.assertEqual(len(b),142);self.assertEqual(b[:2],b'\xff\x3f')
        self.assertEqual(len(r.packet(r.SET,data=b)),158)

    def test_real_c_wire_compatibility(self):
        """Compile actual firmware codec, NOT a Python-only echo implementation."""
        root=Path(__file__).resolve().parents[4]
        app=root/'firmware/PICO_CAN/App'
        with tempfile.TemporaryDirectory() as d:
            exe=str(Path(d)/'wire')
            subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-Wpedantic',
                '-I'+str(app),'-I'+str(app/'robot'), str(root/'firmware/PICO_CAN/tests/test_robot_link.c'),
                str(app/'board_fsm.c'),str(app/'robot/Communicate/robot_link.c'),str(app/'robot/Modules/motor_network.c'),
                str(app/'robot/Peripheral/rs_motor.c'),'-lm','-o',exe],check=True,capture_output=True)
            lines=subprocess.check_output([exe,'--wire'],text=True).splitlines()
        core=r.Controller(0,nonce=777)
        for line in lines:
            frames=r.Parser().feed(bytes.fromhex(line),0)
            self.assertEqual(len(frames),1)
            core.receive(frames[0],0)
        state = next(value for kind, value in core.events if kind == 'fsm')
        self.assertIn(('activity', dict(stamp=100, idle=123456, rx=3456, tx=7890, invalid=2,
            gaps=3, errors=258, peak=38.2, tec=22, rec=11, lec=5, flags=2)), core.events)
        self.assertIn(('kd', 600), core.events)
        rates = [v for k, v in core.events if k == 'rate']
        self.assertEqual([(v['bus'], v['hz']) for v in rates], [(2, 300), (3, 300)])
        self.assertEqual(state, dict(state='ZERO_TORQUE', target='ZERO_TORQUE', pending=False,
                                     fault=0, members=0x3fff, acks=0x3fff, stopped=False, rc_owns_modes=True))
        self.assertEqual(core.nodes[1]['p'],1.25)
        self.assertAlmostEqual(core.nodes[1]['v'],-.1)
        self.assertEqual(core.nodes[1]['v_age'],0)
        self.assertEqual(core.info['uid'],'0102030405060708090a0b0c')
        self.assertEqual(core.events[-1][1]['bms_mv'],48000)
        self.assertEqual(core.events[-1][1]['power_mv'],47900)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.c=r.Controller(0,nonce=1234)
        self.c.receive(info(self.c),0)
        for mid in range(1,15): self.c.receive(node(mid),0)

    def arm(self, mid=1, duration=10):
        c=self.c;c.enable(mid,duration,0);accepted(c,r.ENABLE,mid,0);c.receive(node(mid,11),0)

    def kinds(self):
        return [wire[3] for wire in self.c.outbox]

    def test_activity_report_is_optional_and_does_not_renew_leases(self):
        c = self.c
        c.events.clear()
        data = r.ACTIVITY_DATA.pack(*([0] * 6), 0xffff, 0, 0, 0, 0)
        for bad in (data[:-1], data[:-1]+b'\x04', data[:-2]+b'\x07\x00',
                    data[:24]+r.struct.pack('<H', 1001)+data[26:]):
            c.receive((r.ACTIVITY_REPORT, 100, 123, bad), .10)
        c.receive((r.ACTIVITY_REPORT, 100, 456, data), .11)
        self.assertFalse(c.events)
        c.receive((r.ACTIVITY_REPORT, 100, 123, data), .12)
        self.assertIsNone(c.events[-1][1]['peak'])
        self.assertEqual(c.last_rx, 0)
        self.assertFalse(c.outbox)

    def test_rate_reports_are_read_only_and_topology_checked(self):
        c = self.c
        data = r.RATE_DATA.pack(300, *([0] * 19))
        for members, kind, other, copies in [(127, r.RATE_REPORT, r.DUAL_RATE_REPORT, 1),
                                             (16383, r.DUAL_RATE_REPORT, r.RATE_REPORT, 2)]:
            c.receive(fsm(r.DEBUG, members=members), 0)
            c.events.clear()
            payload = data * copies
            c.receive((other, 100, 123, data * (3 - copies)), .01)
            c.receive((kind, 100, 456, payload), .01)
            for bad in (payload[:-1], payload[:-76] + r.RATE_DATA.pack(0, *([0] * 19)),
                        payload[:-76] + r.RATE_DATA.pack(300, 128, *([0] * 18))):
                c.receive((kind, 100, 123, bad), .01)
            self.assertFalse(c.events)
            c.receive((kind, 100, 123, payload), .02)
            self.assertEqual([(k, d['bus'], d['hz']) for k, d in c.events],
                             [('rate', 2, 300), ('rate', 3, 300)][:copies])
            self.assertEqual(c.last_rx, 0)
            self.assertFalse(c.outbox or c.owns)

    def test_partial_feedback_excludes_idle_reads_and_restarts_on_change(self):
        nodes = {i: r.decode_node(node(i, 11 if i == 3 else 0)[3], 0, 0) for i in range(1, 8)}
        group = dict(state='DEBUG_RESERVED', pending=False, members=127)
        def sample(stamp, now=0):
            count = [20 * stamp // 1000] * 7
            count[2] = 300 * stamp // 1000
            rate = dict(stamp=stamp, hz=300, rx=count)
            return r.can_sample(dict(stamp=stamp), rate, None, group, nodes, now)
        start, end = sample(0), sample(1000)
        self.assertEqual(end.feedback_hz(start), [None, None, 300, None, None, None, None])
        self.assertFalse(end.neutral)
        self.assertIsNone(sample(1000, .4).rate)
        nodes[1] = r.decode_node(node(1, 11)[3], 0, 0)
        self.assertIsNone(sample(1200).feedback_hz(end))
        group['pending'] = True
        self.assertIsNone(sample(1200).rate)

    def test_kd_only_in_idle_standby_with_fresh_readback(self):
        c = self.c
        c.receive(state(), 0)
        c.receive(fsm(rc=True), 0)
        for token, data in ((999, b'\x58\x02'), (123, b''), (123, b'\x01\x00'),
                            (123, r.KD_DATA.pack(850))):
            c.receive((r.KD_REPORT, 100, token, data), .01)
        self.assertEqual(c.kd_rx, float('-inf'))
        with self.assertRaises(ValueError): c.set_kd(350, .02)
        c.receive((r.KD_REPORT, 100, 123, r.KD_DATA.pack(600)), .02)
        self.assertEqual(c.last_rx, 0)
        for value in (-50, 1, 850, 100.0, False):
            with self.assertRaises(ValueError): c.set_kd(value, .03)
        for frame in (fsm(r.DEBUG), fsm(r.DAMPING), fsm(dest=r.DEBUG)):
            c.receive(frame, .03)
            with self.assertRaises(ValueError): c.set_kd(350, .04)
        c.receive(fsm(rc=True), .04)
        for field, value in (('v', math.nan), ('v_age', 301),
                             ('fault_word', 1), ('phase', 'ACTIVE')):
            c.nodes[7][field] = value
            with self.assertRaises(ValueError): c.set_kd(350, .05)
            c.receive(node(7), .05)
        del c.nodes[14]
        c.nodes[7]['v'] = -.101  # Drafting a gain does not enable a motor.
        self.assertFalse(r.kd_ready(dict(c.fsm, members=0x3fff), c.nodes, .06))
        self.assertTrue(r.kd_ready(c.fsm, c.nodes, .06))
        with self.assertRaises(ValueError): c.set_kd(350, .6)
        self.assertEqual(self.kinds(), [])
        c.set_kd(350, .06)
        self.assertFalse(c.owns)
        self.assertEqual(self.kinds(), [r.SET_KD])
        self.assertEqual(c.outbox[0][14:-2], b'\x5e\x01')

    def test_kd_requires_matching_ack_then_readback(self):
        c = self.c
        c.receive(state(), 0)
        c.receive(fsm(), 0)
        original = (r.KD_REPORT, 100, 123, r.KD_DATA.pack(600))
        updated = (r.KD_REPORT, 101, 123, r.KD_DATA.pack(0))
        c.receive(original, 0)
        c.set_kd(0, .01)
        with self.assertRaises(ValueError): c.set_kd(800, .01)
        with self.assertRaises(ValueError): c.request_mode(r.DAMPING, .01)
        seq = c.kd_request.seq
        ack = bytes((r.SET_KD, 0, 0))
        c.receive((r.ACK, seq+1, 123, ack), .02)
        c.receive(updated, .02)
        self.assertFalse(c.kd_request.accepted)
        c.receive((r.ACK, seq, 123, ack), .03)
        c.receive(original, .03)
        self.assertTrue(c.kd_request.accepted)
        c.receive(updated, .04)
        self.assertIsNone(c.kd_request)
        self.assertIn(('kd', 0), c.events)
        c.set_kd(800, .05)
        c.receive((r.ACK, c.kd_request.seq, 123, bytes((r.SET_KD, 1, 0))), .06)
        self.assertIsNone(c.kd_request)
        c.set_kd(450, .07)
        c.step(.9)
        self.assertIsNone(c.kd_request)
        self.assertFalse(c.latched or c.owns)
        self.assertNotIn(r.STOP, self.kinds())

    def test_connect_read_only(self):
        c=r.Controller(0,nonce=9);c.step(0)
        self.assertEqual(c.outbox,[r.packet(r.HELLO,token=9)])
        c.receive(info(c),.01);c.outbox.clear();c.step(.02)
        self.assertEqual([p[3] for p in c.outbox],[r.PING])
        self.assertFalse(c.owns)

    def test_diagnostic_reasons_are_session_scoped_and_do_not_extend_lease(self):
        c = self.c
        c.events.clear()
        d = r.DIAGNOSTIC_DATA.pack(1, 13, 1, 11, 4, 5, 0)
        c.receive((r.DIAGNOSTIC, 100, 999, d), .1)
        c.receive((r.DIAGNOSTIC, 100, 123, d[:-1]), .1)
        self.assertFalse(c.events)
        c.receive((r.DIAGNOSTIC, 100, 123, d), .1)
        self.assertIn('RC_SIGNAL', c.events[-1][1])
        d = r.DIAGNOSTIC_DATA.pack(2, 9, 1, 11, 5, 6, -123)
        c.receive((r.DIAGNOSTIC, 101, 123, d), .2)
        self.assertIn('EFFORT', c.events[-1][1])
        self.assertIn('-123', c.events[-1][1])
        self.assertEqual(c.last_rx, 0)
        self.assertFalse(c.outbox)

    def test_wrong_info_and_old_firmware(self):
        with self.assertRaises(ValueError):self.c.receive(info(self.c,signature=0x14A20C02),0)
        with self.assertRaises(ValueError):self.c.receive(info(self.c,signature=0),0)
        with self.assertRaises(ValueError):r.Controller(0).step(3.01)
        c=r.Controller(0,nonce=20);c.receive(info(self.c),0);self.assertEqual(c.token,0)
        with self.assertRaises(ValueError): self.c.receive(info(self.c,token=456),0)

    def test_stale_and_finite_duration(self):
        with self.assertRaises(ValueError):self.c.enable(1,10,.31)
        for seconds in (0,61,math.nan,math.inf):
            with self.assertRaises(ValueError):self.c.enable(1,seconds,0)

    def test_enable_many_skips_unready(self):
        c=self.c
        c.receive(node(2, phase=11), 0)
        queued, skipped = c.enable_many([1, 2, 3], 10, 0)
        self.assertEqual(queued, [1, 3])
        self.assertEqual([m for m, _ in skipped], [2])
        self.assertEqual(sum(1 for w in c.outbox if w[3] == r.ENABLE), 2)
        self.assertEqual(sorted(c.deadlines), [1, 3])

    def test_moving_enable_needs_confirmed_debug_and_starts_neutral(self):
        c = self.c
        c.nodes[1]['v'] = -5
        c.nodes[2]['v'] = 4
        for frame in (fsm(), fsm(r.STANDBY, r.DEBUG), fsm(r.DAMPING)):
            c.receive(frame, 0)
            with self.assertRaises(ValueError): c.enable(1, 10, 0)
        self.assertFalse(c.outbox)
        c.receive(fsm(r.DEBUG, rc=True), 0)
        c.nodes[3]['fault_word'] = 1
        c.nodes[4]['v_age'] = 301
        c.enable(1, 10, 0)
        queued, skipped = c.enable_many([2, 3, 4, 8], 10, 0)
        self.assertEqual(queued, [2])
        self.assertEqual([mid for mid, _ in skipped], [3, 4, 8])
        for mid in (1, 2): accepted(c, r.ENABLE, mid, .01)
        c.step(.02)
        self.assertEqual(c.targets, {1: r.ZERO, 2: r.ZERO})
        self.assertEqual(r.Parser().feed(c.outbox[-1], .02)[0][3], b'\x03\x00' + bytes(20))

    def test_no_set_before_enable_ack(self):
        c=self.c;c.enable(1,10,0);c.step(.01)
        self.assertNotIn(r.SET,self.kinds())
        accepted(c,r.ENABLE,1,.01);c.step(.02)
        self.assertIn(r.SET,self.kinds())
        wire=next(p for p in c.outbox if p[3]==r.SET)
        self.assertEqual(r.Parser().feed(wire,0)[0][3],b'\x01\x00'+bytes(10))
        with self.assertRaises(ValueError):c.apply(1,[0,0,0,0,0],.02)

    def test_damping_renews_before_fsm_and_zero_supersedes(self):
        c = self.c
        c.receive(state(), 0)
        c.receive(fsm(), 0)
        c.request_mode(r.DAMPING, 0)
        seq = c.seq
        c.receive((r.ACK,seq,123,bytes((r.MODE,0,r.DAMPING))), .01)
        for t in (.01, .05, .09):
            c.step(t)
        self.assertEqual(self.kinds().count(r.KEEP_DAMPING), 3)
        self.assertNotIn(r.SET, self.kinds())
        with self.assertRaises(ValueError): c.enable(1, 10, .1)
        c.request_mode(r.STANDBY, .1)
        c.receive((r.ACK,seq,123,bytes((r.MODE,0,r.DAMPING))), .11)
        c.receive((r.ACK,c.seq,123,bytes((r.MODE,0,r.STANDBY))), .12)
        c.receive(fsm(), .13)
        self.assertTrue(c.owns)  # Boot standby is not an explicit disarm confirmation.
        c.receive(fsm(stopped=True), .14)
        self.assertFalse(c.owns)
        c.step(.15)
        self.assertNotIn(r.KEEP_DAMPING,self.kinds())

    def test_zero_retires_debug_commands_and_late_enable(self):
        c = self.c
        c.receive(state(), 0); c.receive(fsm(r.DEBUG), 0)
        self.arm(); c.enable(2,10,0); seq = c.seq
        c.step(.01)
        with self.assertRaises(ValueError): c.request_mode(r.DAMPING,.02)
        c.request_mode(r.STANDBY,.03)
        c.receive((r.ACK,seq,123,bytes((r.ENABLE,0,2))), .04)
        c.step(.04)
        self.assertFalse(c.targets)
        self.assertEqual(self.kinds(), [r.MODE])

    def test_external_damping_remains_read_only(self):
        c = self.c
        c.receive(state(), 0); c.receive(fsm(r.DAMPING), 0); c.step(0)
        self.assertFalse(c.owns)
        self.assertEqual(self.kinds(), [r.PING])
        with self.assertRaises(ValueError): c.request_mode(r.DAMPING,0)
        with self.assertRaises(ValueError): c.enable(1,10,0)

    def test_damping_from_running_debug_cancels_old_targets(self):
        c = self.c
        c.receive(state(), 0); c.receive(fsm(r.DEBUG), 0)
        self.arm(); c.apply(1, (0,0,.25,0,0), .01); c.step(.01)
        self.assertIn(r.SET, self.kinds())
        c.request_mode(r.DAMPING, .02)
        self.assertEqual(self.kinds(), [r.MODE])
        self.assertFalse(c.targets or c.deadlines)
        c.receive((r.ACK,c.seq,123,bytes((r.MODE,0,r.DAMPING))), .03)
        c.receive(fsm(r.DAMPING), .04); c.step(.05)
        self.assertIn(r.KEEP_DAMPING, self.kinds())
        self.assertNotIn(r.SET, self.kinds())

    def test_rc_takeover_retires_debug_before_or_after_late_ack(self):
        for first in ('fsm', 'ack'):
            c = r.Controller(0)
            c.receive(info(c),0); c.receive(state(),0); c.receive(fsm(r.DEBUG),0)
            c.receive(node(),0); c.enable(1,10,0); accepted(c,r.ENABLE,1,0)
            c.step(.01)
            self.assertIn(r.SET,[wire[3] for wire in c.outbox])
            retired = (r.ACK,c.seq,123,bytes((r.SET,r.ACK_RETIRED,0)))
            pending = fsm(r.DEBUG, r.DAMPING)
            for frame in ((pending, retired) if first == 'fsm' else (retired, pending)):
                c.receive(frame, .02)
                self.assertFalse(c.owns or c.latched or c.outbox)
            c.receive(fsm(r.DAMPING), .03); c.step(.06)
            self.assertEqual([wire[3] for wire in c.outbox], [r.PING])
            c.stop('stop'); c.receive(retired,.07)
            self.assertEqual([wire[3] for wire in c.outbox], [r.STOP])

    def test_rc_disarm_supersedes_debug_and_link_damping(self):
        for mode in (r.DEBUG, r.DAMPING):
            for ack_first in (False, True):
                c = r.Controller(0)
                c.receive(info(c), 0); c.receive(state(), 0)
                if mode == r.DEBUG:
                    c.receive(fsm(r.DEBUG), 0); c.receive(node(), 0)
                    c.enable(1, 10, 0); accepted(c, r.ENABLE, 1, 0)
                    cmd = r.SET
                else:
                    c.receive(fsm(), 0); c.request_mode(r.DAMPING, 0)
                    c.receive((r.ACK, c.seq, 123, bytes((r.MODE, 0, r.DAMPING))), .01)
                    cmd = r.KEEP_DAMPING
                c.step(.02)
                self.assertIn(cmd, [w[3] for w in c.outbox])
                ack = (r.ACK, c.seq, 123, bytes((cmd, r.ACK_RETIRED, 0)))
                disarm = fsm(mode, r.STANDBY, rc=True)
                for frame in ((ack, disarm) if ack_first else (disarm, ack)):
                    c.receive(frame, .03)
                    self.assertFalse(c.owns or c.outbox or c.latched)
                c.receive(fsm(stopped=True, rc=True), .08)
                c.step(.12)
                self.assertEqual([w[3] for w in c.outbox], [r.PING])
                c.stop('operator'); c.receive(ack, .13)
                self.assertEqual([w[3] for w in c.outbox], [r.STOP])

    def test_stale_or_missing_mode_telemetry(self):
        c = self.c
        c.receive(state(), 0)
        with self.assertRaises(ValueError): c.request_mode(r.DEBUG, 0)
        c.receive(fsm(), 0); c.request_mode(r.DEBUG, 0)
        c.receive((r.ACK,c.seq,123,bytes((r.MODE,0,r.DEBUG))), .01)
        c.ui_ms = .51; c.receive(state(), .51); c.step(.51)
        self.assertTrue(c.latched)
        self.assertIn(r.STOP, self.kinds())

    def test_apply_caps_and_error_effort(self):
        self.arm();c=self.c;c.apply(1,[.1,0,0,1,0],.01)
        self.assertEqual(c.targets[1],(100,0,0,1000,0))
        with self.assertRaises(ValueError):c.apply(1,[1,0,0,5,0],.02)
        self.assertEqual(c.targets[1],(100,0,0,1000,0))
        with self.assertRaises(ValueError):c.apply(1,[0,0,0,0,0],.101)

    def test_all_14_batch(self):
        for mid in range(1,15): self.arm(mid)
        self.c.step(.01)
        b=r.Parser().feed(self.c.outbox[-1],0)[0][3]
        self.assertEqual(len(b),142);self.assertEqual(b[:2],b'\xff\x3f')

    def test_normal_disable_and_reenable(self):
        self.arm();c=self.c;c.disable(1,.01)
        self.assertNotIn(1,c.targets)
        self.assertNotIn(r.STOP,self.kinds())
        accepted(c,r.DISABLE,1,.02);c.receive(node(1),.03)
        self.assertFalse(c.owns)
        c.enable(1,10,.03)
        self.assertFalse(c.latched)

    def test_stop_pending_enable_is_latched(self):
        self.c.enable(1,10,0);self.c.disable(1,.01)
        self.assertTrue(self.c.latched);self.assertEqual(self.kinds(),[r.STOP])

    def test_ui_freeze(self):
        self.arm();self.c.step(.201)
        self.assertTrue(self.c.latched);self.assertFalse(self.c.owns)
        self.assertIn(r.STOP,self.kinds());self.assertNotIn(r.SET,self.kinds())

    def test_ack_timeout(self):
        c=self.c;c.enable(1,10,0);c.ui_ms=.31;c.step(.31)
        self.assertTrue(c.latched)

    def test_telemetry_timeout(self):
        self.arm();self.c.ui_ms=.51;self.c.step(.51)
        self.assertTrue(self.c.latched)

    def test_readonly_telemetry_loss_closes_without_control(self):
        c = self.c
        c.outbox.clear()
        c.step(.99)
        self.assertFalse(c.owns)
        self.assertEqual(self.kinds(), [r.PING])
        with self.assertRaisesRegex(OSError, '遥测中断'):
            c.step(1.01)
        self.assertNotIn(r.ENABLE, self.kinds())
        self.assertNotIn(r.SET, self.kinds())
        self.assertNotIn(r.STOP, self.kinds())

    def test_duration_requests_disable_not_extend(self):
        self.arm(duration=1);c=self.c;c.ui_ms=1;c.last_rx=1;c.step(1)
        self.assertNotIn(1,c.targets);self.assertIn(r.DISABLE,self.kinds());self.assertFalse(c.latched)
        c.ui_ms=1.31;c.last_rx=1.31;c.step(1.31)
        self.assertTrue(c.latched) # Never pretend a missing stop ACK confirmed.

    def test_stop_clears_unsent(self):
        self.arm();self.c.step(.01);self.c.stop('test')
        self.assertEqual(self.kinds(),[r.STOP])
        self.c.step(.02);self.assertNotIn(r.SET,self.kinds())
        with self.assertRaises(ValueError):self.c.enable(2,10,.02)

    def test_board_latch_clears_all_targets(self):
        self.arm();self.c.receive(state(1),.01)
        self.assertTrue(self.c.latched);self.assertFalse(self.c.owns)

    def test_bad_node_and_wrong_token(self):
        frame=list(node());raw=bytearray(frame[3]);raw[1]=3;frame[3]=bytes(raw)
        with self.assertRaises(ValueError):self.c.receive(frame,0)
        frame=node();self.c.receive((frame[0],frame[1],124,frame[3]),1)
        self.assertEqual(self.c.nodes[1]['received'],0)


class FakeSerial:
    """In-memory UART only, never opens a device path. Provides continuous telemetry."""
    def __init__(self):
        self.parser=r.Parser();self.rx=bytearray();self.writes=[];self.latched=False
        self.phases={i:0 for i in range(1,15)};self.targets={i:r.ZERO for i in range(1,15)}
        self.closed=False;self.online=False;self.last=0;self.fail=False
        self.mode=r.STANDBY
        self.kd=600

    def reply(self, frame):self.rx.extend(r.packet(*frame))

    def write(self, wire):
        if self.fail:raise OSError('fake write failure')
        for kind,seq,token,data in self.parser.feed(wire):
            self.writes.append((kind,data))
            if kind==r.HELLO:
                self.online=True
                self.reply((r.INFO,seq,123,r.INFO_DATA.pack(token,bytes(range(12)),160000000,r.SIGNATURE,100,200)))
            elif kind==r.ENABLE:
                self.phases[data[0]]=11
                self.reply((r.ACK,seq,123,bytes((kind,0,data[0]))))
            elif kind==r.SET_KD:
                self.kd, = r.KD_DATA.unpack(data)
                self.reply((r.ACK,seq,123,bytes((kind,0,0))))
            elif kind==r.MODE:
                self.mode=data[0]
                self.reply((r.ACK,seq,123,bytes((kind,0,self.mode))))
            elif kind==r.DISABLE:
                self.phases[data[0]]=0
                self.reply((r.ACK,seq,123,bytes((kind,0,data[0]))))
            elif kind==r.STOP:
                self.latched=True
                self.phases={i:12 for i in range(1,15)}
                self.reply((r.ACK,seq,123,bytes((kind,0,0))))
        return len(wire)

    def read(self, size):
        time.sleep(.003)
        now=time.monotonic()
        if self.online and now-self.last>.035:
            for mid in range(1,15):self.reply(node(mid,self.phases[mid],stamp=int(now*1000)&0xffffffff))
            self.reply(state(int(self.latched)));self.reply(fsm(self.mode));self.last=now
            self.reply((r.KD_REPORT,100,123,r.KD_DATA.pack(self.kd)))
        data=bytes(self.rx[:size]);del self.rx[:size];return data

    def close(self):self.closed=True


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.fake=FakeSerial()
        self.w=r.Worker('NOT-A-REAL-PORT',self.temp.name,serial_factory=lambda:self.fake)
        self.events=[]
        self.w.start()
        self.wait_for(lambda:any(k=='node' for k,v in self.events))

    def tearDown(self):
        self.w.close();self.w.thread.join(2)
        self.assertFalse(self.w.thread.is_alive())
        self.temp.cleanup()

    def wait_for(self, pred, timeout=2, heartbeat=True):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if heartbeat:self.w.alive()
            while True:
                try:self.events.append(self.w.events.get_nowait())
                except queue.Empty:break
            if pred():return
            time.sleep(.01)
        self.fail('Timed out; events='+repr(self.events[-5:]))

    def enable(self):
        self.w.submit('enable',1,10)
        self.wait_for(lambda:any(k==r.SET for k,d in self.fake.writes))

    def test_kd_round_trip_without_taking_control(self):
        self.wait_for(lambda: ('kd', 600) in self.events)
        self.w.submit('kd', 450)
        self.wait_for(lambda: ('kd_pending', None) in self.events)
        self.assertIn(('kd', 450), self.events)
        self.w.close(); self.w.thread.join(2)
        self.assertEqual([k for k,d in self.fake.writes if k not in (r.HELLO, r.PING)], [r.SET_KD])

    def test_readonly_has_no_files_by_default(self):
        self.assertFalse(any(k in (r.ENABLE,r.SET,r.STOP) for k,d in self.fake.writes))
        self.w.close();self.w.thread.join(2)
        self.assertFalse(list(Path(self.temp.name).iterdir()))
        self.assertTrue(self.fake.closed)
        self.assertFalse(any(k==r.STOP for k,d in self.fake.writes))

    def test_record_only_requested_intervals_and_flush_on_close(self):
        for index in range(2):
            mark = len(self.events)
            self.w.set_recording(True)
            self.wait_for(lambda: any(k == 'recording' for k,v in self.events[mark:]))
            folder = next(v for k,v in self.events[mark:] if k == 'recording')
            mark = len(self.events)
            self.wait_for(lambda: any(k == 'node' for k,v in self.events[mark:]))
            if index == 0:
                self.w.set_recording(False)
            else:
                self.w.close()
            self.wait_for(lambda: ('saved', folder) in self.events)
            self.assertGreater(len((folder/'nodes.csv').read_text().splitlines()), 1)
            self.assertTrue((folder/'wire.bin').stat().st_size)
            self.assertTrue((folder/'commands.jsonl').is_file())
            self.assertEqual(json.loads((folder/'session.json').read_text())['uid'], bytes(range(12)).hex())
        self.assertEqual(len(list(Path(self.temp.name).iterdir())), 2)
        self.assertFalse(any(k in (r.ENABLE,r.SET,r.STOP) for k,d in self.fake.writes))

    def test_recording_error_does_not_close_serial_or_block_stop(self):
        self.enable()
        with patch.object(Path, 'mkdir', side_effect=OSError('disk full')):
            self.w.set_recording(True)
            self.wait_for(lambda: any(k == 'record_error' for k,v in self.events))
        self.assertFalse(self.fake.closed)
        self.w.submit('stop')
        self.wait_for(lambda: any(k == r.STOP for k,d in self.fake.writes))

    def test_enable_disable_disconnect(self):
        self.enable();mark=len(self.events)
        self.w.submit('disable',1)
        self.wait_for(lambda:any(k==r.DISABLE for k,d in self.fake.writes))
        # Only an IDLE event after this disable confirms ownership release;
        # the connect-time IDLE frames must not satisfy this wait.
        self.wait_for(lambda:any(k=='node' and v['id']==1 and v['phase']=='IDLE'
                                 for k,v in self.events[mark:]))
        self.w.close();self.w.thread.join(2)
        self.assertFalse(any(k==r.STOP for k,d in self.fake.writes))

    def test_stop_priority_drops_queued_apply(self):
        self.enable();self.w.submit('apply',1,(.01,0,0,1,0));self.w.submit('stop')
        self.wait_for(lambda:any(k==r.STOP for k,d in self.fake.writes))
        index=next(i for i,(k,d) in enumerate(self.fake.writes) if k==r.STOP)
        time.sleep(.07)
        self.assertFalse(any(k in (r.ENABLE,r.SET) for k,d in self.fake.writes[index+1:]))

    def test_ui_freeze_sends_stop(self):
        self.enable()
        self.wait_for(lambda:any(k==r.STOP for k,d in self.fake.writes),heartbeat=False)

    def test_disconnect_with_active_stops(self):
        self.enable();self.w.close();self.w.thread.join(2)
        self.assertTrue(any(k==r.STOP for k,d in self.fake.writes))
        self.assertTrue(self.fake.closed)

    def test_damping_confirmation_and_disconnect(self):
        self.wait_for(lambda: any(k=='fsm' for k,v in self.events))
        self.w.submit('mode',r.DAMPING)
        self.wait_for(lambda: ('message','板端已确认整组阻尼。') in self.events)
        self.assertIn((r.KEEP_DAMPING,b''),self.fake.writes)
        self.w.close();self.w.thread.join(2)
        index=self.fake.writes.index((r.STOP,b''))
        self.assertNotIn((r.KEEP_DAMPING,b''),self.fake.writes[index:])

    def test_write_failure_exits_and_reports(self):
        self.enable();self.fake.fail=True
        self.wait_for(lambda:any(k=='error' for k,v in self.events))
        self.w.thread.join(2);self.assertFalse(self.w.thread.is_alive())
        self.assertTrue(self.fake.closed)


if __name__=='__main__':unittest.main()
