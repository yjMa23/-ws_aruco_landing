"""Only declared machine/pure-cost clocks are removed from paired math identity."""
import unittest
from compare_actual import semantic

class Comparison(unittest.TestCase):
    def test_machine_clock_is_separate_but_physical_clock_is_not_masked(self):
        a=dict(record='owner_frame',computed_ns=1,value=dict(current_time=1009.65,whole_s=.01,H_s=0))
        b=dict(record='owner_frame',computed_ns=2,value=dict(current_time=1009.65,whole_s=.02,H_s=0))
        self.assertEqual(semantic(a),semantic(b))
        b['value']['current_time']=1009.7;self.assertNotEqual(semantic(a),semantic(b))

    def test_bound_signed_zero_and_qualification_difference_are_not_masked(self):
        for value in (-0.,1.,True):
            self.assertNotEqual(semantic(dict(record='event',value=0.)),semantic(dict(record='event',value=value)))
        self.assertNotEqual(semantic(dict(record='event',H_s=0)),semantic(dict(record='event',H_s=.1)))

    def test_unknown_cost_key_is_not_silently_masked(self):
        self.assertNotEqual(semantic(dict(record='owner_frame',maybe_duration_s=.1)),semantic(dict(record='owner_frame',maybe_duration_s=.2)))

if __name__=='__main__':unittest.main()
