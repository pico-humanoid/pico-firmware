import unittest

from position_feedback import PositionFeedback


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.tracker = PositionFeedback()
        self.node = dict(id=1, phase='ACTIVE', flags=15, fb_age=4, p=1.267,
                         t=.175, target=[1281, 0, 100, 5000, 800])
        self.command = [1282, 0, 100, 5000, 800]

    def sample(self, t):
        return self.tracker.update(t, self.node, self.command)

    def test_small_response(self):
        for tick in range(11):
            self.node['p'] = 1.267 + .001 * (tick % 2)
            self.command[2] = tick * 10
            result = self.sample(tick / 20)
        self.assertEqual(result['error_mrad'], 15)
        self.assertEqual(result['echo_mrad'], 1281)
        self.assertIn('未跟上', result['status'])
        self.assertIn('跟踪中', self.sample(1)['status'])

    def test_recovery(self):
        self.sample(0)
        self.node['p'] = 1.287
        self.assertEqual(self.sample(.05)['status'], '进入容差带')
        for t in [.15, .24, .31]:
            result = self.sample(t)
        self.assertEqual(result['error_mrad'], -5)
        self.assertIn('稳定', result['status'])
        self.node['p'] = 1.29
        self.assertNotIn('稳定', self.sample(.36)['status'])

    def test_ignore_other_modes_and_stale(self):
        for key, value in [('phase', 'IDLE'), ('flags', 3), ('fb_age', 101)]:
            self.assertIsNone(self.tracker.update(0, {**self.node,key:value}, self.command))
        for cmd in [None, [0, 0, 0, 0, 600], [1282, 1, 0, 5000, 800]]:
            self.assertIsNone(self.tracker.update(0, self.node, cmd))

    def test_echo_and_retarget(self):
        self.sample(0)
        self.command[0] = 1267
        self.assertIn('等待', self.sample(.05)['status'])
        self.node['target'][0] = 1267
        self.assertEqual(self.sample(.1)['status'], '进入容差带')


if __name__ == '__main__':
    unittest.main()
