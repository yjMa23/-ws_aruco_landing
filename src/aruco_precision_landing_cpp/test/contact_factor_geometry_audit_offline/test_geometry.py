"""Exact geometry and conservative actual-subset bounds; no numerical source trials."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import audit
import verify_geometry as reader


def example():
    models=[dict(id=i,axis=2,revision=i,problem=dict(columns=2,a=[1.,0.,-1.,0.],b=[.2+i,.3]))for i in range(3)]
    families=[dict(id=0,axis=2,columns=2,original_rows=2,source_group=0,source_leaf=0,rows=[0,1])]
    return models,families


def wire(result):return json.loads(json.dumps(result))


class Geometry(unittest.TestCase):
    def test_exact_duplicate_rows_across_different_full_rhs(self):
        m,f=example();r=audit.pool(m,f,3);self.assertEqual(r['distinct_matrices'],1);self.assertEqual(r['actual_reusable_upper'],2);reader.verify_pool(m,f,3,wire(r))
    def test_negative_zero_is_a_different_geometry(self):
        m,f=example();m[1]['problem']['a'][1]=-0.;r=audit.pool(m,f,3);self.assertEqual(r['distinct_matrices'],2);reader.verify_pool(m,f,3,wire(r))
    def test_row_order_is_not_merged(self):
        m,f=example();f.append({**f[0],'id':1,'rows':[1,0]});r=audit.pool(m,f,6);self.assertEqual(r['distinct_matrices'],2);reader.verify_pool(m,f,6,wire(r))
    def test_unitbox_rows_use_the_original_implicit_order(self):
        m,f=example();f[0]['rows']=[2,5];r=audit.pool(m,f,3);reader.verify_pool(m,f,3,wire(r));self.assertEqual(audit.coefficient(m[0]['problem'],2,0),1.);self.assertEqual(audit.coefficient(m[0]['problem'],5,1),-1.)
    def test_seven_dimensional_original_shape_and_full_identity(self):
        m,f=example()
        for x in m:x['problem']=dict(columns=7,a=[1.,0.,0.,0.,0.,0.,0.],b=[1.])
        f[0].update(columns=7,original_rows=1,rows=[0,4,6]);r=audit.pool(m,f,3);reader.verify_pool(m,f,3,wire(r))
    def test_actual_subset_cannot_claim_all_pool_redundancy(self):
        m,f=example();r=audit.pool(m,f,1);self.assertEqual(r['possible_redundancy'],2);self.assertEqual(r['actual_reusable_upper'],0)
    def test_zero_paid_factors_has_zero_upper(self):
        m,f=example();r=audit.pool(m,f,0);self.assertEqual(r['actual_reusable_upper'],0);reader.verify_pool(m,f,0,wire(r))
    def test_all_distinct_matrices_give_zero_reuse_upper(self):
        m,f=example()
        for i,x in enumerate(m):x['problem']['a'][0]+=i
        self.assertEqual(audit.pool(m,f,3)['actual_reusable_upper'],0)
    def test_finite_small_difference_is_not_approximate_equality(self):
        m,f=example();m[1]['problem']['a'][1]=1e-300;self.assertEqual(audit.pool(m,f,3)['distinct_matrices'],2)


class BadInput(unittest.TestCase):
    def reject(self,change,F=3):
        m,f=example();change(m,f)
        with self.assertRaises(ValueError):audit.pool(m,f,F)
    def test_nonfinite_A_rejects_whole_pool(self):self.reject(lambda m,f:m[1]['problem']['a'].__setitem__(0,float('nan')))
    def test_nonfinite_rhs_is_not_ignored_by_geometry(self):self.reject(lambda m,f:m[1]['problem']['b'].__setitem__(0,float('inf')))
    def test_wrong_columns_and_full_shape_rejected(self):self.reject(lambda m,f:m[1]['problem'].update(columns=7))
    def test_wrong_current_family_constraint_version_shape(self):self.reject(lambda m,f:f[0].update(original_rows=3))
    def test_bool_cannot_be_source_zero(self):self.reject(lambda m,f:f[0].update(source_leaf=False))
    def test_duplicate_source_row_rejected(self):self.reject(lambda m,f:f[0].update(rows=[0,0]))
    def test_negative_or_outside_row_rejected(self):self.reject(lambda m,f:f[0].update(rows=[0,9]))
    def test_duplicate_model_ID_rejected(self):self.reject(lambda m,f:m[1].update(id=0))
    def test_wrong_source_leaf_rejected(self):self.reject(lambda m,f:f[0].update(source_leaf=3))
    def test_actual_factor_count_cannot_exceed_possible_pool(self):self.reject(lambda m,f:None,F=4)
    def test_original_file_sha_cannot_change(self):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'x';p.write_bytes(b'original');digest=hashlib.sha256(p.read_bytes()).hexdigest();audit.frozen(p,digest);p.write_bytes(b'changed')
            with self.assertRaises(ValueError):audit.frozen(p,digest)


class Forgery(unittest.TestCase):
    def reject(self,change):
        m,f=example();r=wire(audit.pool(m,f,3));change(r)
        with self.assertRaises((ValueError,KeyError)):reader.verify_pool(m,f,3,r)
    def test_wrong_actual_work_counter(self):self.reject(lambda r:r.update(actual_factorizations=2))
    def test_forged_actual_hits_not_upper(self):self.reject(lambda r:r.update(actual_reusable_upper=3))
    def test_missing_possible_pair(self):self.reject(lambda r:r['entries'].pop())
    def test_wrong_current_revision(self):self.reject(lambda r:r['entries'][0].__setitem__(3,8))
    def test_bool_cannot_impersonate_leaf_zero(self):self.reject(lambda r:r['entries'][0].__setitem__(1,False))
    def test_forged_matrix_payload(self):self.reject(lambda r:next(iter(r['geometries'].values())).update(key_hex='00'))
    def test_forged_class_multiplicity(self):self.reject(lambda r:next(iter(r['geometries'].values())).update(multiplicity=2))
    def test_forged_histogram(self):self.reject(lambda r:r.update(multiplicity_histogram={'3':2}))


class Gates(unittest.TestCase):
    @staticmethod
    def pools():return [dict(actual_factorizations=10,actual_reusable_upper=6)for _ in range(12)]
    def test_exact_sixty_percent_gate(self):self.assertTrue(audit.gates(self.pools())['necessary_gate'])
    def test_insufficient_global_upper_stops(self):
        p=self.pools();p[0]['actual_reusable_upper']=5;self.assertFalse(audit.gates(p)['necessary_gate'])
    def test_one_heavy_owner_below_half_stops_even_with_good_global_upper(self):
        p=self.pools();p[0]['actual_reusable_upper']=9;p[4]['actual_reusable_upper']=4;self.assertFalse(audit.gates(p)['necessary_gate'])
    def test_missing_owner_rejected(self):
        with self.assertRaises(ValueError):audit.gates(self.pools()[:-1])
    def test_static_bounds_cannot_claim_actual_savings(self):
        r=audit.gates(self.pools());self.assertIsNone(r['actual_cache_hits']);self.assertIsNone(r['actual_saved_ms']);self.assertFalse(r['source_gate_pass']);self.assertFalse(r['adoptable']);self.assertFalse(r['full_offline_goal_pass'])


class Clocks(unittest.TestCase):
    def test_complete_static_scope(self):reader.clocks(dict(whole_audit_before_encoding_ms=20.),dict(exit=0,launcher_total_ms=25.,encoding_fsync_ms=2.))
    def test_parent_cannot_omit_output(self):
        with self.assertRaises(ValueError):reader.clocks(dict(whole_audit_before_encoding_ms=20.),dict(exit=0,launcher_total_ms=21.,encoding_fsync_ms=2.))
    def test_nonfinite_cost_rejected(self):
        with self.assertRaises(ValueError):reader.clocks(dict(whole_audit_before_encoding_ms=20.),dict(exit=0,launcher_total_ms=float('nan'),encoding_fsync_ms=2.))
    def test_failed_or_incomplete_process_rejected(self):
        with self.assertRaises(ValueError):reader.clocks(dict(whole_audit_before_encoding_ms=20.),dict(exit=1,launcher_total_ms=25.,encoding_fsync_ms=2.))


class OriginalDistinct(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/distinct_original_factor_rows.json.xz').read_bytes()))
    def test_all7530_possible_and_actual_matrices_are_distinct(self):
        r=self.case['report'];self.assertTrue(r['pass_geometry']);self.assertFalse(r['necessary_gate']);self.assertEqual(r['total_actual_factors'],7530);self.assertEqual(r['total_reusable_upper'],0)
        for p in r['per_owner']:self.assertEqual(p['possible_pairs'],p['actual_factorizations']);self.assertEqual(p['possible_pairs'],p['distinct_matrices']);self.assertEqual(p['actual_reusable_upper'],0)
    def test_full_original_P_initial_family_targets_are_exactly_different(self):
        s=self.case['selected'];m=s['models'];f=[s['family']];p=audit.pool(m,f,2);self.assertEqual(p['distinct_matrices'],2);reader.verify_pool(m,f,2,wire(p));entry=s['first_differing_entry']
        self.assertEqual(audit.coefficient(m[0]['problem'],entry['row'],entry['column']),entry['left']);self.assertEqual(audit.coefficient(m[1]['problem'],entry['row'],entry['column']),entry['right'])
    def test_all_heavy_owners_have_zero_upper_not_missing_records(self):
        p=self.case['report']['per_owner'];self.assertEqual(len(p),12)
        for i in (4,5,8,9,10,11):self.assertGreater(p[i]['actual_factorizations'],1000);self.assertEqual(p[i]['actual_reusable_upper_fraction'],0.)
    def test_original_clocks_preserve_static_full_scope(self):reader.clocks(self.case,self.case['launcher'])
    def test_static_negative_result_cannot_claim_source_or_global_impossibility(self):
        r=self.case['report'];self.assertIsNone(r['actual_cache_hits']);self.assertIsNone(r['actual_saved_ms']);self.assertTrue(self.case['global_cross_owner_reuse_not_audited'])
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass'):self.assertFalse(r[key])
    def test_stopped_cli_cannot_repeat_fixed_audit(self):
        import subprocess
        r=subprocess.run(['python3',str(Path(__file__).parent/'audit.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')

if __name__=='__main__':unittest.main()
