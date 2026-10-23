"""Exact replay of the sole recorded diagnostic, no numeric kernel call."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
import verify as v


class ActualTraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path=Path(__file__).parent/'fixtures/case0_llt_failure.json.xz'
        assert hashlib.sha256(path.read_bytes()).hexdigest()=='849847cacdbab718d94c1d67d6e810a871ee7348642f0dc6231a5e327f57a3c9'
        fixture=json.loads(lzma.decompress(path.read_bytes()))
        assert all(hashlib.sha256(text.encode()).hexdigest()==fixture['sha256'][key]for key,text in fixture['raw'].items())
        cls.raw=fixture['raw']

    def data(self):return(self.raw['input'].splitlines()[0].encode(),json.loads(self.raw['stdout']),json.loads(self.raw['stderr']))

    def test_recorded_loss_of_spd_and_factor_pivot_are_exact(self):
        r=v.verify(*self.data());self.assertEqual((r['lane'],r['iteration']),(10,27));self.assertEqual(r['mechanism'],'GRAM_FORMATION_LOST_SPD')
        self.assertGreater(F(r['exact_gram_det']),0);self.assertLess(F(r['recorded_effective_H_det']),0);self.assertEqual(r['replayed_pivot'],0.)
        self.assertTrue(r['mechanism_proved']);self.assertEqual(r['old_screen_status_unchanged'],'STOP')

    def test_condition_scope_and_seventeen_current_points(self):
        r=v.verify(*self.data());self.assertTrue(r['condition_is_not_original_unscaled_LP']);self.assertEqual(len(r['available_points_checked']),17)
        self.assertGreater(F(r['condition_lower_exact']),10**24);self.assertLess(F(r['condition_upper_exact']),3*10**25)
        self.assertTrue(all(F(x['min_slack_exact'])>0 for x in r['available_points_checked']))

    def test_recorded_h_or_factor_cannot_be_replaced(self):
        for field in('H','factor_raw'):
            literal,result,trace=self.data();trace[field]['values'][0]=1.
            with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_original_p_unitbox_and_state_cannot_be_changed(self):
        for field in('G_original','rho','w'):
            literal,result,trace=self.data();trace[field]['values'][0]=-1.
            with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_saved_point_must_satisfy_same_original_p(self):
        literal,result,trace=self.data();trace['available_points'][0]['point'][0]=2.
        with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_failure_cannot_be_promoted(self):
        literal,result,trace=self.data();result['valid']=True
        with self.assertRaises(ValueError):v.verify(literal,result,trace)
        literal,result,trace=self.data();trace['source_gate_pass']=True
        with self.assertRaises(ValueError):v.verify(literal,result,trace)


if __name__=='__main__':unittest.main()
