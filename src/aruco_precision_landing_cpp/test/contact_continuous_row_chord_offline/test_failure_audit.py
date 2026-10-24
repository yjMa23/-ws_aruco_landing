"""Necessary-box arithmetic and disjoint-clock audit; never calls the real probe."""
from fractions import Fraction as F
import unittest
from audit_failure import linear_floor,ledger


def curves():return [dict(kind='current_state_taylor',reference=1009.65,mean_pva=[0.,0.,0.])for _ in range(6)]
def clocks():
    return [dict(record='group',math_ms=10.)for _ in range(4)]+[dict(record='upper',total_s=.02,raw=dict(backend_attempted=True,backend=dict(total_s=.01))),dict(record='lower',total_s=.005,phase_called=False)],dict(core_inclusive_ms=50.,dom_ms=46.)


class Audit(unittest.TestCase):
    def test_all_256_corners_and_flat_vertical_lower(self):
        error=[(F(0),F(0))for _ in range(6)];error[2]=(F(-.003),F(.004));r=linear_floor(curves(),1009.65,F(.16),error)
        self.assertEqual(r['corners'],256);self.assertGreaterEqual(F(r['floor_exact']),F(.004));self.assertLess(F(r['floor_exact']),F(.004)+F(1e-8))
    def test_other_axis_interval_is_not_silently_removed(self):
        error=[(F(0),F(0))for _ in range(6)];error[4]=(F(-.01),F(.01));r=linear_floor(curves(),1009.65,F(.16),error);self.assertGreaterEqual(F(r['floor_exact']),F(.132)*F(.01))
    def test_bad_interval_rejected(self):
        with self.assertRaises(ValueError):linear_floor(curves(),1009.65,F(.16),[(F(1),F(0))for _ in range(6)])
    def test_ledger_keeps_frame_and_other_work(self):
        records,timing=clocks();r=ledger(records,timing);self.assertEqual(r['native_within_backend_ms'],10.);self.assertEqual(r['backend_upper_lower_ms'],25.);self.assertEqual(r['frame_other_qr_refresh_callback_encoding_ms'],15.);self.assertEqual(r['core_outside_frame_ms'],10.);self.assertTrue(r['frame_alone_over_25ms']);self.assertFalse(r['source_gate_pass'])
    def test_overlapping_or_missing_cost_rejected(self):
        records,timing=clocks();timing['core_inclusive_ms']=39.
        with self.assertRaises(ValueError):ledger(records,timing)
        with self.assertRaises(ValueError):ledger(records[1:],dict(core_inclusive_ms=50.,dom_ms=46.))
    def test_nonfinite_cost_rejected(self):
        records,timing=clocks();records[-1]['total_s']=float('nan')
        with self.assertRaises(ValueError):ledger(records,timing)


if __name__=='__main__':unittest.main()
