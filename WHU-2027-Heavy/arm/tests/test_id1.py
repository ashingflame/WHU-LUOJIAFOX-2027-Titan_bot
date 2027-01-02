from unittest import TestCase
from check_id1 import check


def trace(*heads):
    return [dict(ms=i+10, id='0x000', ext=0, dlc=8, data=h+' 79 a2 7f f7 fe 1b 19')
            for i,h in enumerate(heads)]


class Id1Tests(TestCase):
    def test_transition(self):
        self.assertEqual(check(trace('01','11','11','01','01')), [0,1,0])

    def test_missing_or_wrong_feedback(self):
        for heads in [('01',),('01','11'),('01','16','01'),('01','11','81','01'),
                      ('01','11','01','11'),('11','01')]:
            with self.assertRaises(ValueError):
                check(trace(*heads))

    def test_invalid_frames(self):
        for change in [dict(id='0x12'),dict(ext=1),dict(dlc=4),dict(ms=10),
                       dict(data='01 00 33 09 00 00 00 00'),dict(frames=4)]:
            rows=trace('01','11','01')
            rows[1 if 'ms' in change else 0].update(change)
            with self.assertRaises(ValueError):
                check(rows)
