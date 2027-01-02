"""Run from arm with python -m unittest discover -s tests -p test_dm_feedback.py."""
import csv
import unittest
from dm_feedback import TABLE, decode, load_profiles


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.profiles = load_profiles()

    def test_limits(self):
        for node in range(1, 7):
            expected = (12.5, 30, 10) if node < 4 else (
                (12.566, 50, 5) if node == 4 else (12.566, 20, 120))
            prefix = [0x12 if node == 4 else 0, 3, 0]
            self.assertEqual(decode(self.profiles, node, prefix + [65535,4095,4095,0,0]), expected)
            self.assertEqual(decode(self.profiles, node, prefix + [0]*5), tuple(-x for x in expected))

    def test_mismatch_and_bounds(self):
        for n, field, value in [(4,0,0), (1,0,18), (1,1,0), (1,2,16), (1,3,65536),
                                (1,4,-1), (1,5,4096)]:
            slot = [0,3,0,0,0,0,0,0]
            slot[field] = value
            with self.assertRaises(ValueError):
                decode(self.profiles,n,slot)

    def test_survey(self):
        with (TABLE.parent / '机械臂MIT复测-20270101-0117.csv').open(encoding='utf-8-sig') as f:
            rows = list(csv.reader(f))[1:]
        self.assertEqual([int(r[0]) for r in rows], list(range(1,7)))
        for row in rows:
            actual = decode(self.profiles,int(row[0]),[int(v,0) for v in row[1:9]])
            for result, ref in zip(actual,row[9:]):
                self.assertAlmostEqual(result,float(ref),places=6)
