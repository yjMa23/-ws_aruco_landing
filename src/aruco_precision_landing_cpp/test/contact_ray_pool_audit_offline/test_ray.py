"""Exact mathematical ray screen and strict causal-prefix diagnostics."""
from fractions import Fraction as F
import unittest
import ray


def model(id=0):return dict(id=id,revision=0,problem=dict(columns=2,a=[1.,1.],b=[.25]))
def events():return [dict(record='upper',group=0,leaf=i,revision=0,q=[q,q],admitted=True,weights=[q,0.,0.,0.,0.],total_s=.001,raw=dict(backend_attempted=True))for i,q in enumerate((1.,.5))]
def scan(records=None):return ray.scan([model(0),model(1)],{(0,0):'0',(0,1):'0',(1,1):'0'},events()if records is None else records,{0:'.125',1:'.125'})


class Ray(unittest.TestCase):
    def test_exact_convex_minimum_and_independent_subgradient(self):
        m=model();v,b=ray.coefficients(m,[0],[1.]);r=ray.minimum([2.,2.],0,v,b);self.assertEqual(F(r['alpha']),2);self.assertEqual(ray.check(m,[2.,2.],0,[0],[1.],r),F(1,2))
    def test_negative_q_selects_zero_scale_without_negative_weight(self):
        m=model();v,b=ray.coefficients(m,[0],[1.]);r=ray.minimum([-1.,-1.],0,v,b);self.assertEqual(F(r['alpha']),0);self.assertEqual(ray.check(m,[-1.,-1.],0,[0],[1.],r),2)
    def test_zero_v_has_zero_optimum_scale(self):self.assertEqual(ray.minimum([1.,-1.],0,[0,0],1)['alpha'],'0')
    def test_zero_q_and_zero_scale(self):self.assertEqual(ray.minimum([0,0],F(1,4),[1,1],F(1,4))['upper'],'1/4')
    def test_unbounded_ray_is_unsupported_not_minus_infinity(self):self.assertIsNone(ray.minimum([1,1],0,[1,1],-3))
    def test_negative_rhs_still_certifies_same_original_problem(self):
        m=model();m['problem']['b']=[-.25];v,b=ray.coefficients(m,[0],[1.]);r=ray.minimum([1,1],0,v,b);self.assertEqual(ray.check(m,[1,1],0,[0],[1.],r),F(-1,4))
    def test_negative_weight_rejected(self):
        with self.assertRaises(ValueError):ray.coefficients(model(),[0],[-1e-30])
    def test_forged_alpha_or_bound_rejected(self):
        m=model();v,b=ray.coefficients(m,[0],[1.]);r=ray.minimum([1,1],0,v,b)
        for key,value in [('alpha','2'),('upper','0')]:
            bad=dict(r);bad[key]=value
            with self.assertRaises(ValueError):ray.check(m,[1,1],0,[0],[1.],bad)
    def test_nonfinite_bool_bad_shape_and_row_rejected(self):
        for x in (float('nan'),True):
            with self.assertRaises(ValueError):ray.minimum([x,0],0,[1,1],0)
        with self.assertRaises(ValueError):ray.coefficients(model(),[9],[1.])
        with self.assertRaises(ValueError):ray.minimum([1],0,[1],0)
    def test_target_rows_recomputed_instead_of_source_bound_reuse(self):
        m=model();m['problem']['b']=[.5];v,b=ray.coefficients(m,[0],[1.]);r=ray.minimum([1,1],0,v,b);self.assertEqual(ray.check(m,[1,1],0,[0],[1.],r),F(1,2))


class Prefix(unittest.TestCase):
    def test_current_query_never_uses_its_own_or_future_oracle(self):
        r=scan();self.assertEqual([x['pool_before']for x in r],[0,1]);self.assertEqual(r[0]['upper'],'2');self.assertFalse(r[0]['covered']);self.assertEqual(r[1]['selected']['source']['event'],0);self.assertTrue(r[1]['covered']);self.assertFalse(r[1]['direct_covered'])
    def test_owner_pool_resets_between_owners(self):self.assertEqual(scan()[0]['pool_before'],0);self.assertEqual(scan()[0]['pool_before'],0)
    def test_later_group_can_use_previously_paid_same_owner(self):
        e=events();e[1]['group']=1;r=scan(e);self.assertEqual(r[1]['selected']['source']['group'],0)
    def test_bad_version_duplicate_order_and_cost_rejected(self):
        changes=[lambda e:e[0].update(revision=1),lambda e:e[1].update(leaf=0),lambda e:e[0].update(total_s=float('nan')),lambda e:e[0].update(admitted=False)]
        for change in changes:
            e=events();change(e)
            with self.assertRaises(ValueError):scan(e)
        e=events();e[0]['group']=1
        with self.assertRaises(ValueError):scan(e)
    def test_future_L_changes_diagnostic_not_any_support(self):
        a=scan();b=ray.scan([model(0),model(1)],{(0,0):0,(0,1):0},events(),{0:1000.});self.assertEqual([x['upper']for x in a],[x['upper']for x in b]);self.assertEqual([x['pool_before']for x in a],[x['pool_before']for x in b])
    def test_source_nonnegative_and_dimensions_rejected(self):
        e=events();e[0]['weights'][0]=-1.
        with self.assertRaises(ValueError):scan(e)
        e=events();e[0]['weights']=[]
        with self.assertRaises(ValueError):scan(e)




class Median(unittest.TestCase):
    def test_independent_weighted_median_matches_convex_subgradient(self):
        from verify_ray import optimum
        for q in ([F(1),F(2)],[F(-1),F(1)],[F(0),F(0)]):
            for v in ([F(1),F(1)],[F(-2),F(3)],[F(0),F(0)]):
                for b in (F(0),F(1,4),F(4)):
                    a,value=optimum(q,F(1,4),v,b);expected=ray.minimum(q,F(1,4),v,b);self.assertEqual((str(a),str(value)),(expected['alpha'],expected['upper']))
    def test_unbounded_ray_not_certified(self):
        from verify_ray import optimum
        self.assertIsNone(optimum([F(1),F(1)],F(0),[F(1),F(1)],F(-3)))
    def test_flat_minimum_uses_first_nonnegative_point(self):
        from verify_ray import optimum
        self.assertEqual(optimum([F(1),F(2)],F(0),[F(1),F(1)],F(0))[0],1)

class RealFailure(unittest.TestCase):
    def setUp(self):
        import json,lzma
        from pathlib import Path
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/insufficient_ideal_prefix.json.xz').read_bytes()))
    def test_every_available_ray_has_independent_optimum(self):
        from verify_ray import optimum
        c=self.case;e=c['entry'];m=c['model'];best=F(e['constant'])+sum(map(abs,map(F,e['q'])))
        for source in c['available_paid_prefix_pool']:
            self.assertLess(source['event'],c['event']);v,b=ray.coefficients(m,source['rows'],source['weights']);r=optimum(list(map(F,e['q'])),F(e['constant']),v,b)
            if r is not None:best=min(best,r[1])
        p=e['selected'];self.assertEqual(ray.check(m,e['q'],e['constant'],p['source']['rows'],p['source']['weights'],p),best);self.assertEqual(best,F(e['upper']))
    def test_large_ideal_improvement_is_still_insufficient(self):
        e=self.case['entry'];self.assertGreater(F(e['direct_upper'])-F(e['upper']),F('.04'));self.assertGreater(F(e['upper'])-F(e['optimistic_final_L']),F('.019'));self.assertFalse(e['covered'])
    def test_negative_weight_rejected_in_real_original_P(self):
        c=self.case;e=c['entry'];p=e['selected'];w=list(p['source']['weights']);w[0]=-1.
        with self.assertRaises(ValueError):ray.check(c['model'],e['q'],e['constant'],p['source']['rows'],w,p)
    def test_forged_real_bound_rejected(self):
        c=self.case;e=c['entry'];p=dict(e['selected']);p['upper']='0'
        with self.assertRaises(ValueError):ray.check(c['model'],e['q'],e['constant'],p['source']['rows'],p['source']['weights'],p)
    def test_coverage_and_optimistic_cost_cannot_qualify_source(self):
        c=self.case;self.assertEqual([(r['covered'],r['requests'])for r in c['coverage']if r['axis']in (2,4,5)],[(1,49),(0,58),(0,60)]);self.assertGreater(c['optimistic_remaining_core_ms'],28.);self.assertFalse(c['necessary_gate']);self.assertFalse(c['source_gate_pass']);self.assertFalse(c['adoptable']);self.assertFalse(c['full_offline_goal_pass'])
        for key in ('new_complete_window_s','observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(c[key])
    def test_stopped_cli_cannot_restart_audit(self):
        import subprocess
        from pathlib import Path
        r=subprocess.run(['python3',str(Path(__file__).parent/'audit.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


class Provenance(unittest.TestCase):
    def test_exact_previous_source_is_accepted(self):
        from verify_ray import earlier_source
        source=dict(event=0,group=0,leaf=0,revision=0,rows=[0],weights=[1.]);earlier_source(dict(source),source,1)
    def test_bool_cannot_impersonate_zero_source_metadata(self):
        from verify_ray import earlier_source
        source=dict(event=0,group=0,leaf=0,revision=0,rows=[0],weights=[1.])
        for key in ('event','group','leaf','revision'):
            bad=dict(source);bad[key]=False
            with self.assertRaises(ValueError):earlier_source(bad,source,1)
    def test_current_source_cannot_impersonate_paid_prefix(self):
        from verify_ray import earlier_source
        source=dict(event=1,group=0,leaf=0,revision=0,rows=[0],weights=[1.])
        with self.assertRaises(ValueError):earlier_source(source,source,1)


if __name__=='__main__':unittest.main()
