import unittest
from stroke_profile import Stroke,PROFILES
class ProfileTest(unittest.TestCase):
    def test_all(self):
        self.assertEqual(set(PROFILES),{3,6,7})
        for mid in PROFILES:
            self.assertEqual(Stroke(mid,1).limits,(.05,.06) if mid==3 else (.10,.08))
            for stage in range(1,len(PROFILES[mid])+1):
                p=Stroke(mid,stage)
                d,v=p.limits
                self.assertLess(p.end,9.9)
                self.assertEqual(p.sample(0),(0,0))
                self.assertAlmostEqual(p.sample(.25+p.duration)[0],d)
                self.assertAlmostEqual(p.sample(p.end)[0],0)
                prev=0
                for j in range(int(p.end*1000)+2):
                    x,y=p.sample(j/1000)
                    self.assertTrue(-1e-9<=x<=d+1e-9 and abs(y)<=v)
                    self.assertLessEqual(abs(x-prev),.001*v+1e-9)
                    prev=x
            self.assertEqual(p.limits,(.5,.15))
    def test_isolation(self):
        for mid in (1,2,4,5):
            with self.assertRaises(ValueError):Stroke(mid,1)
        for mid in (6,7):
            with self.assertRaises(ValueError):Stroke(mid,1).id3_command(1,0,0,0)
