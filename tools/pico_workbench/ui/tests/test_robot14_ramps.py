import unittest
from test_robot14_model import info, node, accepted, fsm
import robot14_model as m

class DirectTargets(unittest.TestCase):
    def arm(self, drive, version=m.SIGNATURE, **profile):
        c = m.Controller(0)
        c.profiles[1] = dict(m.guards.defaults(5), **profile)
        c.receive(info(c, signature=version), 0)
        c.receive(fsm(), 0)
        c.receive(node(), 0)
        c.nodes[1]['native'] = True
        c.enable(1, 10, 0, drive)
        accepted(c, m.ENABLE, 1, 0)
        kind,stamp,token,data = node(1,11)
        raw = list(m.NODE_DATA.unpack(data))
        raw[7] = 128+drive
        c.receive((kind,stamp,token,m.NODE_DATA.pack(*raw)),0)
        return c

    def test_direct_and_hold(self):
        for drive in (0, 5):
            for goal in (-1., -.1, .1, 1.):
                c = self.arm(drive)
                c.manual_target(1, drive, goal if drive else (goal,0,0,1,.1), 0)
                for t in (.001,.025,.05):
                    c.step(t)
                    payload = c.outbox[-1][14:-2]
                    self.assertEqual(int.from_bytes(payload[2:4], 'little', signed=True),round(goal*1000))

    def test_reject_without_queued_movement(self):
        for drive in (0, 5):
            c = self.arm(drive)
            for goal in (1.001, -1.001):
                with self.assertRaises(ValueError):
                    c.manual_target(1, drive, goal if drive else (goal,0,0,1,.1), 0)
            c.step(.02)
            self.assertEqual(c.targets[1], m.ZERO)

    def test_error_independent_of_travel(self):
        for drive in (0, 5):
            for version in (m.LEGACY_SIGNATURE, m.C04_SIGNATURE, m.SIGNATURE):
                c = self.arm(drive, version)
                c.nodes[1]['p'] = -.001
                goal = 1. if version == m.SIGNATURE else .1
                with self.assertRaises(ValueError):
                    c.manual_target(1, drive, goal if drive else (goal,0,0,1,0), 0)
                self.assertEqual(c.targets[1], m.ZERO)

    def test_independent_position_caps_during_request_and_feedback(self):
        for drive in (0,5):
            for mit,csp in ((.03,.2),(.2,.03)):
                c = self.arm(drive,mit_error=mit,csp_error=csp)
                cap = csp if drive else mit
                def apply(goal):
                    c.manual_target(1, drive, goal if drive else (goal,0,0,1,0), .001)
                with self.assertRaisesRegex(ValueError, 'CSP' if drive else 'MIT'):
                    apply(cap+.001)
                self.assertEqual(c.targets[1],m.ZERO)
                apply(cap)
                self.assertFalse(c.latched)
                self.feedback(c,drive,0,.02)
                self.assertFalse(c.latched)
                self.feedback(c,drive,-1,.03)
                self.assertTrue(c.latched)
                self.assertIn('CSP' if drive else 'MIT',c.host_stop)

    def feedback(self,c,drive,p,now):
        kind,stamp,token,data=node(1,11,c.targets[1],stamp=round(now*1000))
        raw=list(m.NODE_DATA.unpack(data))
        raw[7:9]=[128+drive,p]
        c.receive((kind,stamp,token,m.NODE_DATA.pack(*raw)),now)

    def test_tolerance_affects_accuracy_only(self):
        for drive in (0,5):
            for tol in (.005,.01):
                c = self.arm(drive,tolerance=tol)
                c.manual_target(1,drive,.2 if drive else (.2,0,0,1,0),.001)
                for t in (.01,.11,.21,.31,.41,.51,.61):
                    self.feedback(c,drive,194,t)
                result=c.nodes[1]['position_tracking']
                self.assertEqual(result['settled'],tol==.01)
                self.assertEqual(result['error_mrad'],6)
                self.assertEqual(result['tolerance_rad'],tol)
                self.assertFalse(c.latched)
                self.assertEqual(c.targets[1][0],200)

    def test_legacy_tracking_does_not_raise_a_lower_user_cap(self):
        for drive in (0,5):
            c=self.arm(drive, m.C04_SIGNATURE, mit_error=.02,csp_error=.3)
            self.assertEqual(c.watches[1].limits['mit_error'],.02)
            self.assertEqual(c.watches[1].limits['csp_error'],.1)
