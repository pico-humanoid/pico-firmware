import unittest
import robot14_model as m

class TorquePreviewTests(unittest.TestCase):
    def test_ratings_and_live_limits(self):
        for mid in range(1,15):
            small = mid in (1,2,3,8,9,10)
            rated = 5 if small else 14
            for value in (rated,-rated):
                result = m.torque_preview(mid,value)
                self.assertFalse(result['exceeds_rating'])
                self.assertEqual(result['exceeds_stall'],None if small else True)
                self.assertEqual(result['exceeds_desktop'], False)
                self.assertEqual(result['exceeds_ros'], False)
            self.assertTrue(m.torque_preview(mid,rated+.01)['exceeds_rating'])

    def test_stall_and_invalid(self):
        self.assertFalse(m.torque_preview(7,9.5)['exceeds_stall'])
        self.assertTrue(m.torque_preview(7,-9.51)['exceeds_stall'])
        for value in (float('inf'),float('nan')):
            with self.assertRaises(ValueError):
                m.torque_preview(3,value)

    def test_command_bounds(self):
        for mid in range(1,15):
            limit = 5 if mid in (1,2,3,8,9,10) else 14
            for sign in (1,-1):
                for check in (lambda v: m.target(v,mid), lambda v: m.ros_target(v,0,mid)):
                    self.assertEqual(check((0,0,limit*sign,0,0))[2], limit*sign*1000)
                    with self.assertRaises(ValueError):
                        check((0,0,(limit+.001)*sign,0,0))

    def test_feedback_trip(self):
        for mid in range(1, 15):
            value = '5' if mid in (1, 2, 3, 8, 9, 10) else '14'
            for ros in (False, True):
                self.assertIn(f'力矩上限 {value} Nm', m.torque_info(mid, ros))
            self.assertIn(f'反馈力矩超限 · ID {mid}（', m.stop_description(bytes([0, 17, mid])))

    def test_profiles_by_firmware(self):
        for mid in range(1,15):
            small = mid in (1,2,3,8,9,10)
            for drive in (2,5):
                self.assertEqual(m.native_current_limit(mid,drive),4.7 if small else 5.3)
                self.assertEqual(m.native_current_limit(mid,drive,m.C06_SIGNATURE),
                                 .55 if (mid,drive)==(7,5) else .50)
            self.assertEqual(m.torque_limit(mid,m.C06_SIGNATURE), 5 if small else 9.5)
            with self.assertRaises(ValueError):
                m.ros_target((0,0,14,0,0),0,mid,m.C06_SIGNATURE)
        with self.assertRaises(ValueError):
            m.native_current_limit(1,0)
