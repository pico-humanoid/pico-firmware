import unittest
from id1_friction import FrictionTrial, LEG_S


class TrialTests(unittest.TestCase):
    def test_previous_partial_return(self):
        self.assertEqual(FrictionTrial(1.547).sample(LEG_S+2, 1.551, 0), (1.547, -.06))

    def test_both_signs(self):
        for leg, direction in [(0,1),(1,-1)]:
            goal = 1.547 if leg else 1.562
            for offset in range(-4, 19):
                ctrl = FrictionTrial(1.547)
                p = goal - direction*offset/1000
                t = leg*LEG_S + 2
                self.assertEqual(ctrl.sample(t,p,direction*.056)[1],0.)
                ff = ctrl.sample(t+.1,p,0)[1]
                self.assertTrue(0 <= direction*ff <= .12)
                if offset <= 2:
                    self.assertEqual(ff,0.)
                if offset >= 6:
                    self.assertAlmostEqual(ff, direction*.12)

    def test_hysteresis_and_reversal(self):
        ctrl = FrictionTrial(1.547)
        self.assertEqual(ctrl.sample(2.,1.560,0)[1],0)
        self.assertEqual(ctrl.sample(2.1,1.559,0)[1],0)
        self.assertEqual(ctrl.sample(2.2,1.557,0)[1],.09)
        self.assertEqual(ctrl.sample(2.3,1.562,0)[1],0)
        self.assertEqual(ctrl.sample(5.9,1.551,0)[1],-.06)

    def test_full_trajectory(self):
        ctrl = FrictionTrial(1.547)
        for j in range(7601):
            t = j/1000
            p, ff = ctrl.sample(t,1.554,0)
            self.assertTrue(1.547 <= p <= 1.562)
            self.assertLessEqual(abs(ff),.12)
            if t < .95 or 3.3 <= t <= 4.75 or t >= 7.1:
                self.assertEqual(ff,0.)
            if j in (0,3800,7600):
                self.assertEqual(p,1.562 if j==3800 else 1.547)

    def test_bad_inputs(self):
        ctrl = FrictionTrial(1.547)
        ctrl.sample(1,1.547,0)
        for args in [(.9,1.55,0),(7.61,1.548,0),(1,float('nan'),0),(1,1.55,float('inf'))]:
            with self.assertRaises(ValueError):
                ctrl.sample(*args)
