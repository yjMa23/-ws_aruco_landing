"""Self-contained actual-record and corruption tests for POINT ray certificates."""
import copy
import unittest
import verify_point_ray as reader

class PointRayFraction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.records=reader.load_records(reader.DEFAULT_RECORDS)

    def test_all_bundled_actual_cpp_records_and_original_gates(self):
        report=reader.audit_records(self.records)
        self.assertTrue(report['all_required_original_gaps_pass'])
        self.assertEqual(len(report['results']),10)

    def test_cached_witness_direction_is_distinct_from_current_endpoint(self):
        row=next(r for r in self.records if r['case']=='saved_endpoint_114')
        self.assertNotEqual(row['q'],row['witness_q'])
        self.assertTrue(reader.audit_record(row)['tight'])

    def test_full_original_problem_and_direction_identity_cannot_be_changed(self):
        row=self.records[0]
        for kind in ['omit_row','wrong_q','wrong_constant']:
            bad=copy.deepcopy(row)
            if kind=='omit_row':bad['problem']['a']=bad['problem']['a'][7:];bad['problem']['b']=bad['problem']['b'][1:]
            elif kind=='wrong_q':bad['q'][0]*=-1
            else:bad['constant_interval'][0]-=1
            with self.subTest(kind=kind),self.assertRaises(ValueError):reader.audit_record(bad)

    def test_numeric_gate_does_not_replace_full_strict_point(self):
        bad=copy.deepcopy(self.records[0]);bad['lower']['witness']['point'][0]=2.
        with self.assertRaises(ValueError):reader.audit_record(bad)

    def test_upper_corruptions_are_rejected(self):
        for kind in ['negative_weight','wrong_residual','wrong_bound']:
            bad=copy.deepcopy(self.records[0]);p=bad['upper_proof']
            if kind=='negative_weight':p['weights'][0]*=-1
            elif kind=='wrong_residual':p['residual'][0]=[1.,1.]
            else:p['upper']-=1e-6
            with self.subTest(kind=kind),self.assertRaises(ValueError):reader.audit_record(bad)

    def test_overclaimed_lower_and_point_outer_are_rejected(self):
        for kind in ['lower','point_outer','value']:
            bad=copy.deepcopy(self.records[0])
            if kind=='lower':bad['lower_bound']+=1e-6
            elif kind=='point_outer':bad['lower']['point_interval'][0]=[2.,2.]
            else:bad['lower']['witness']['value']=[1.,1.]
            with self.subTest(kind=kind),self.assertRaises(ValueError):reader.audit_record(bad)

    def test_phase_status_or_point_cannot_bypass_original_contract(self):
        source=next(r for r in self.records if r.get('phase_calls')==1)
        for kind in ['status','point']:
            bad=copy.deepcopy(source)
            if kind=='status':bad['lower']['phase']['status']=1
            else:bad['lower']['phase']['primal'][0]=2.
            with self.subTest(kind=kind),self.assertRaises(ValueError):reader.audit_record(bad)

    def test_optional_overflow_preserves_original_finite_strict_point(self):
        row=next(r for r in self.records if r['case']=='optional_recert_overflow')
        result=reader.audit_record(row)
        self.assertFalse(result['tight'])
        self.assertFalse(result['tight_required'])
        self.assertEqual(row['lower']['witness']['point'],[.8,.8,.8,0.,0.,0.,0.])
        bad=copy.deepcopy(row);bad['lower']['phase_called']=True
        with self.assertRaises(ValueError):reader.audit_record(bad)

    def test_missing_or_duplicate_record_is_rejected(self):
        for bad in [self.records[:-1],self.records+[self.records[0]]]:
            with self.assertRaises(ValueError):reader.audit_records(bad)

if __name__=='__main__':unittest.main()
