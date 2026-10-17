"""原窗口拒绝反例；只隔离接受逻辑，不替换原actual轨迹。"""
import math
import unittest
from test_actual_contact_reference import sampled_original_window_accepted


class OriginalWindowAcceptance(unittest.TestCase):
    def test_outside_window_even_if_sampled_settled(self):
        tc,first=1014.55,1015.3136605033707
        for event in [first,tc-.001,math.nextafter(tc,-math.inf),math.nextafter(tc,math.inf)]:
            with self.subTest(first=event):
                self.assertFalse(sampled_original_window_accepted(tc,event,first+.1))
        self.assertTrue(sampled_original_window_accepted(tc,tc,tc+.1))

    def test_missing_nonfinite_and_reversed_events(self):
        tc=1014.55
        self.assertFalse(sampled_original_window_accepted(None,tc,tc+.1))
        for invalid in [-1.,math.nan,math.inf,-math.inf]:
            for times in [(invalid,tc,tc+.1),(tc,invalid,tc+.1),(tc,tc,invalid)]:
                with self.subTest(times=times):
                    self.assertFalse(sampled_original_window_accepted(*times))
        self.assertFalse(sampled_original_window_accepted(tc,tc,tc-.1))


if __name__=='__main__':
    unittest.main()
