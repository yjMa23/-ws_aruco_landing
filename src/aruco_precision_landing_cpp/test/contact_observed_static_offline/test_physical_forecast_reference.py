"""Independent bounds from full saved P; no Source or optimizer execution."""
from fractions import Fraction as F
import copy
import gzip
import json
import math
from pathlib import Path
import struct
import unittest

from physical_forecast_reference import BASE_QUERIES, BinRows, Interval as I, PhysicalPointVerifier, Rejected, certified_cell_errors, physical_catalog, sine_cosine, sparse_upper, verify_bin_queries, verify_physical_header


class SparseCertificateTest(unittest.TestCase):
    def test_saved_full_1736_row_problem_certificates(self):
        path=Path(__file__).parent/'fixtures/physical_forecast_certificate.json.gz'
        fixture=json.loads(gzip.decompress(path.read_bytes()))
        self.assertEqual(fixture['schema'],'physical_forecast_sparse_certificate_fixture_v1')
        p=fixture['problem'];self.assertEqual((p['columns'],len(p['b'])),(7,1736))
        def row_at(index):
            return p['a'][index*7:(index+1)*7],p['b'][index]
        self.assertEqual(len(fixture['certificates']),18)
        for c in fixture['certificates']:
            bound=sparse_upper(c['q'],c['rows'],c['weights'],row_at)
            self.assertLessEqual(bound,F(c['upper']))
            self.assertLess(F(c['upper'])-bound,F(1e-9))

    def test_residual_covers_unsolved_coordinates_and_unitbox(self):
        row=lambda index:([1.,0.],.25)
        self.assertEqual(sparse_upper([1.,2.],[0],[1.],row),F(.25)+2)
        self.assertEqual(sparse_upper([-1.,2.],[],[],row),3)
        self.assertEqual(sparse_upper([1.,0.],[0],[.5],row),F(.625))

    def test_invalid_weights_rows_and_objectives_reject(self):
        row=lambda index:([1.],.25)
        invalid=[([1.],[0],[-1.]),([1.],[0],[math.nan]),([1.],[-1],[1.]),
                 ([1.],[0,0],[1.,1.]),([1.],[True],[1.]),([1.],[0],[]),
                 ([math.inf],[],[]),([],[],[])]
        for q,rows,weights in invalid:
            with self.subTest(q=q,rows=rows,weights=weights),self.assertRaises(Rejected):
                sparse_upper(q,rows,weights,row)
        with self.assertRaises(Rejected):
            sparse_upper([1.,2.],[0],[1.],row)


class DirectedIntervalTest(unittest.TestCase):
    def test_basic_arithmetic_contains_exact_endpoint_values(self):
        for x in [I(-3.,2.),I(0.),I(1e-200),I(-.01,.02)]:
            for y in [I(1.,4.),I(-.3,-.1),I(1e-100)]:
                for value,exact in [(x+y,[F(a)+F(b) for a in (x.lo,x.hi) for b in (y.lo,y.hi)]),
                                    (x-y,[F(a)-F(b) for a in (x.lo,x.hi) for b in (y.lo,y.hi)]),
                                    (x*y,[F(a)*F(b) for a in (x.lo,x.hi) for b in (y.lo,y.hi)]),
                                    (x/y,[F(a)/F(b) for a in (x.lo,x.hi) for b in (y.lo,y.hi)])]:
                    self.assertLessEqual(F(value.lo),min(exact))
                    self.assertGreaterEqual(F(value.hi),max(exact))

    def test_square_and_root_have_verified_signs(self):
        self.assertEqual(I(-1.,2.).square().lo,0.)
        root=I(2.).root()
        self.assertLessEqual(F(root.lo)**2,2)
        self.assertGreaterEqual(F(root.hi)**2,2)
        self.assertEqual(I(0.).root().lo,0.)

    def test_invalid_intervals_divisors_and_overflow_reject(self):
        for args in [(math.nan,),(math.inf,),(2.,1.)]:
            with self.assertRaises(Rejected):I(*args)
        with self.assertRaises(Rejected):I(1.)/I(-1.,1.)
        with self.assertRaises(Rejected):I(-1.).root()
        with self.assertRaises(Rejected):I(1e308)*I(1e308)


class PhysicalBinTest(unittest.TestCase):
    def setUp(self):
        folder=Path(__file__).parent/'fixtures'
        self.context=json.loads(gzip.decompress((folder/'physical_forecast_bin_context.json.gz').read_bytes()))
        self.saved=json.loads(gzip.decompress((folder/'physical_forecast_certificate.json.gz').read_bytes()))
        c=self.context
        self.rows=BinRows(c['problem'],c['spec'],c['history'],c['bin_count'],c['index'],c['origin'])

    def test_all_1736_rebuilt_rows_and_original_query_values_match_bits(self):
        p=self.saved['problem'];self.assertEqual(len(self.rows),1736)
        def bits(values):return struct.pack('<'+str(len(values))+'d',*values)
        a=[];b=[]
        for i in range(len(self.rows)):
            row,rhs=self.rows[i];a.extend(row);b.append(rhs)
        self.assertEqual(bits(a),bits(p['a']))
        self.assertEqual(bits(b),bits(p['b']))
        for query in self.context['queries']:
            q,pad=self.rows.direction(query['tau'],query['derivative'],query['sign'])
            self.assertEqual(bits(q),bits(query['q']))
            self.assertEqual(bits([pad]),bits([query['query_pad']]))

    def test_new_rows_preserve_the_static_physical_function(self):
        c=self.context;spec=c['spec'];scale=spec['scale']
        lower=max(F(s['value'])-F(s['epsilon']) for s in c['history'])
        upper=min(F(s['value'])+F(s['epsilon']) for s in c['history'])
        self.assertLess(lower,upper)
        constant=(lower+upper)/2
        x=[(constant-F(spec['offset']))/F(scale[0]),F(0),F(0),F(0),F(0),F(0),F(.78125)]
        self.assertTrue(all(abs(v)<=1 for v in x))
        # A retained leaf can exclude this physical point. Its original rows
        # stay intact; the new rows must be valid for the physical class.
        for i in range(self.rows.original_rows,len(self.rows)):
            row,b=self.rows[i]
            self.assertLessEqual(sum((F(a)*v for a,v in zip(row,x)),F(0)),F(b))

    def test_invalid_frequency_domains_and_objectives_reject(self):
        c=self.context
        for count,index in [(0,0),(31,0),(32,-1),(32,32),(64,64)]:
            with self.assertRaises(Rejected):
                BinRows(c['problem'],c['spec'],c['history'],count,index,c['origin'])
        for tau,d,sign in [(-.01,0,1),(1.01,0,1),(.5,3,1),(.5,0,0)]:
            with self.assertRaises(Rejected):self.rows.direction(tau,d,sign)

    def test_sine_cosine_contains_independent_high_precision_intervals(self):
        import mpmath as mp
        from mpmath.libmp import to_rational
        mp.iv.dps=80
        for interval in [I(-7.5,-7.49),I(-math.pi/2),I(0.),I(.3),I(1.,1.01),I(-2.,2.),I(1e10)]:
            result=sine_cosine(interval);arg=mp.iv.mpf([interval.lo,interval.hi])
            for actual,expected in zip(result,[mp.iv.sin(arg),mp.iv.cos(arg)]):
                low,high=[F(*to_rational(v)) for v in expected._mpi_]
                self.assertLessEqual(F(actual.lo),low)
                self.assertGreaterEqual(F(actual.hi),high)


class BinEvidenceTest(unittest.TestCase):
    def setUp(self):
        folder=Path(__file__).parent/'fixtures'
        self.context=json.loads(gzip.decompress((folder/'physical_forecast_bin_context.json.gz').read_bytes()))
        saved=json.loads(gzip.decompress((folder/'physical_forecast_certificate.json.gz').read_bytes()))
        c=self.context;self.rows=BinRows(c['problem'],c['spec'],c['history'],c['bin_count'],c['index'],c['origin'])
        queries=[]
        for tau,d in BASE_QUERIES:
            for sign in (-1,1):
                index=next(i for i,q in enumerate(c['queries']) if (q['tau'],q['derivative'],q['sign'])==(tau,d,sign))
                cert=saved['certificates'][index];template=c['queries'][index]
                offset=I(sign)*I(c['spec']['offset']) if d==0 else I(0.)
                upper=(I(cert['upper'])+I(template['query_pad'])+offset).hi
                queries.append(dict(tau=tau,derivative=d,sign=sign,rows=cert['rows'],weights=cert['weights'],
                                    linear_upper=cert['upper'],query_pad=template['query_pad'],upper=upper,diagnostic={}))
        self.record=dict(bin_count=32,index=28,original_rows=len(c['problem']['b']),rows=len(self.rows),queries=queries)

    def test_all_saved_queries_pass_exact_upper_checks(self):
        checked=verify_bin_queries(self.record,self.rows)
        self.assertEqual(len(checked),18)
        self.assertEqual(checked,[F(q['upper']) for q in self.record['queries']])

    def test_claims_and_query_mapping_cannot_replace_proofs(self):
        for change in ['negative_weight','under_linear','under_absolute','under_pad','wrong_time','duplicate_query','missing_query','wrong_rows']:
            with self.subTest(change=change):
                record=copy.deepcopy(self.record);q=record['queries'][0]
                if change=='negative_weight':q['weights'][0]=-1.
                elif change=='under_linear':q['linear_upper']-=1e-6
                elif change=='under_absolute':q['upper']-=1e-6
                elif change=='under_pad':q['query_pad']=math.nextafter(q['query_pad'],-math.inf)
                elif change=='wrong_time':q['tau']+=.001
                elif change=='duplicate_query':record['queries'][1]=copy.deepcopy(q)
                elif change=='missing_query':record['queries'].pop()
                else:record['rows']-=1
                with self.assertRaises(Rejected):verify_bin_queries(record,self.rows)


class ContinuousPhysicalTest(unittest.TestCase):
    def test_all_actual_cpp_cells_contain_independent_fraction_construction(self):
        path=Path(__file__).parent/'fixtures/physical_forecast_cells.json.gz'
        fixture=json.loads(gzip.decompress(path.read_bytes()))
        expected=certified_cell_errors(fixture['point_bounds'],fixture['strip_mean_pva'],fixture['jerk_caps'],fixture['origin'])
        self.assertEqual(len(expected),200)
        for cell,actual in zip(expected,fixture['cells']):
            for axis,declared in zip(cell,actual['axis_error']):
                for (lo,hi),(left,right) in zip(axis,declared):
                    self.assertLessEqual(F(left),lo)
                    self.assertGreaterEqual(F(right),hi)

    def test_quadratic_and_velocity_saturating_remainders(self):
        def interval(value):
            f=float(value)
            return [math.nextafter(f,-math.inf) if F(f)>value else f,
                    math.nextafter(f,math.inf) if F(f)<value else f]
        axis=dict(current=[[0.,0.],[0.,0.],[1.,1.]],physical_acceleration_cap=1.,
                  position=[dict(tau=t,lower=interval(F(t)**2/2)[0],upper=interval(F(t)**2/2)[1]) for t in (0.,.45,.5,.55,1.)],
                  velocity=[dict(tau=t,lower=t,upper=t) for t in (0.,.5,1.)])
        cells=certified_cell_errors([copy.deepcopy(axis) for _ in range(6)],[[0.,0.,0.]]*6,[0.]*6,1028.)
        for k,cell in enumerate(cells):
            l,r=F(k/200.),F((k+1)/200.)
            for errors in cell:
                for derivative,values in enumerate([(l*l/2,r*r/2),(l,r),(F(1),F(1))]):
                    self.assertLessEqual(errors[derivative][0],min(values))
                    self.assertGreaterEqual(errors[derivative][1],max(values))

    def test_incomplete_anchor_coverage_and_empty_intersection_reject(self):
        path=Path(__file__).parent/'fixtures/physical_forecast_cells.json.gz'
        fixture=json.loads(gzip.decompress(path.read_bytes()))
        for change in ('missing_anchor','empty_current'):
            with self.subTest(change=change):
                points=copy.deepcopy(fixture['point_bounds'])
                if change=='missing_anchor':points[0]['position'].pop(2)
                else:points[0]['current'][0]=[2.,1.]
                with self.assertRaises(Rejected):
                    certified_cell_errors(points,fixture['strip_mean_pva'],fixture['jerk_caps'],fixture['origin'])


class PhysicalIdentityTest(unittest.TestCase):
    def setUp(self):
        origin=1000.+.05*3
        history=[dict(time=1000.+.05*k,value=0.,epsilon=.01) for k in range(4)]
        self.histories=[copy.deepcopy(history) for _ in range(6)]
        self.data=dict(origin=origin,observation_sequence=3,axes=[])
        for axis in range(6):
            model=dict(id=axis,key=[0,axis,0,0],revision=1,samples=4,observed=origin,
                       spec=dict(harmonic=axis in (2,4,5)))
            self.data['axes'].append(dict(axis=axis,generation=0,expected_samples=4,observed=origin,models=[model]))
        self.header=dict(record='physical_refinement_begin',schema='physical_forecast_v1',origin=origin,
                         observation_sequence=3,base_queries=[list(v) for v in BASE_QUERIES],
                         translation_queries=[[.5,0],[.55,0]],axes=[dict(axis=axis,generation=0,samples=4,
                             models=[dict(model_id=axis,key=[0,axis,0,0],revision=1)]) for axis in range(6)])

    def test_exact_catalog_has_complete_base_and_extra_closed_covers(self):
        catalog=physical_catalog(self.data,self.histories)
        self.assertEqual(len(catalog),163)
        self.assertEqual({key[3] for key in catalog if key[:3]==(2,2,64)},set(range(64)))
        self.assertEqual({key[3] for key in catalog if key[:3]==(4,4,32)},set(range(32)))
        verify_physical_header(self.header,self.data,self.histories)

    def test_bad_current_history_model_generation_and_header_reject(self):
        for change in ('history','samples','observed','generation','duplicate_model','boolean_revision'):
            with self.subTest(change=change):
                data=copy.deepcopy(self.data);histories=copy.deepcopy(self.histories);model=data['axes'][2]['models'][0]
                if change=='history':histories[2][-1]['time']-=.001
                elif change=='samples':model['samples']-=1
                elif change=='observed':model['observed']-=.001
                elif change=='generation':model['key'][2]+=1
                elif change=='duplicate_model':data['axes'][2]['models'].append(copy.deepcopy(model))
                else:model['revision']=True
                with self.assertRaises(Rejected):physical_catalog(data,histories)
        for key in ('observation_sequence','origin','base_queries','axes'):
            with self.subTest(header=key):
                header=copy.deepcopy(self.header)
                if key in ('origin','observation_sequence'):header[key]+=1
                else:header[key].pop()
                with self.assertRaises(Rejected):verify_physical_header(header,self.data,self.histories)
        header=copy.deepcopy(self.header);header['axes'][0]['models'][0]['revision']=True
        with self.assertRaises(Rejected):verify_physical_header(header,self.data,self.histories)


class CompletePointEvidenceTest(unittest.TestCase):
    def setUp(self):
        PhysicalIdentityTest.setUp(self);self.records=[]
        for axis,a in enumerate(self.data['axes']):
            model=a['models'][0]
            model['problem']=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[1.]*4)
            model['spec']=dict(harmonic=False,scale=[.001,.0001],offset=0.,reference=1000.,amplitude=0.,frequency=0.)
            rows=BinRows(model['problem'],model['spec'],self.histories[axis],1,0,self.data['origin']);queries=[]
            for tau,d in BASE_QUERIES:
                for sign in (-1,1):
                    q,pad=rows.direction(tau,d,sign);linear=I(0.)
                    for value in q:linear=linear+I(abs(value))
                    upper=(I(linear.hi)+I(pad)+I(0.)).hi
                    queries.append(dict(tau=tau,derivative=d,sign=sign,rows=[],weights=[],linear_upper=linear.hi,
                                        query_pad=pad,upper=upper,diagnostic=dict(backend_attempted=False)))
            self.records.append(dict(record='physical_bin',schema='physical_forecast_v1',axis=axis,model_id=model['id'],
                                     key=model['key'],revision=model['revision'],samples=4,observed=self.data['origin'],
                                     bin_count=1,index=0,original_rows=4,rows=4,queries=queries))

    def test_complete_evidence_aggregates_without_promoting_numerical_points(self):
        verifier=PhysicalPointVerifier(self.data,self.histories,self.header)
        for record in self.records:verifier.add(record)
        points,mean,summary=verifier.finish()
        self.assertEqual((len(points),len(mean),summary['bins'],summary['queries']),(6,6,6,108))
        self.assertEqual(mean,[[0.,0.,0.]]*6)
        self.assertFalse(summary['source_registered'])

    def test_missing_duplicate_and_stale_bindings_reject(self):
        verifier=PhysicalPointVerifier(self.data,self.histories,self.header)
        for record in self.records[:-1]:verifier.add(record)
        with self.assertRaises(Rejected):verifier.finish()
        verifier=PhysicalPointVerifier(self.data,self.histories,self.header);verifier.add(self.records[0])
        with self.assertRaises(Rejected):verifier.add(self.records[0])
        for field in ('revision','samples','observed','key'):
            with self.subTest(field=field):
                record=copy.deepcopy(self.records[0])
                if field=='key':record[field][-1]+=1
                else:record[field]+=1
                verifier=PhysicalPointVerifier(self.data,self.histories,self.header)
                with self.assertRaises(Rejected):verifier.add(record)


class WorldPhysicalTest(unittest.TestCase):
    def fixture(self):
        fixture=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/physical_forecast_cells.json.gz').read_bytes()))
        means=fixture['strip_mean_pva'];origin=fixture['origin']
        anchor=dict(time_s=origin,body_position_ned=[0.,0.,0.],body_velocity_ned=[0.,0.,0.])
        rounding=dict(kind='first_body_coasting_to_ned',origin=origin,anchor=anchor,strip_mean_pva=means,
                      world_mean_pva=means,delta_p=[[0.,0.]]*3,delta_v=[[0.,0.]]*3,delta_a=[[0.,0.]]*3)
        return fixture,anchor,rounding

    def check(self,fixture,anchor,rounding,world=None,cells=None):
        from physical_forecast_reference import verify_world_cells
        return verify_world_cells(fixture['point_bounds'],fixture['strip_mean_pva'],fixture['jerk_caps'],fixture['origin'],
                                  fixture['strip_mean_pva'] if world is None else world,anchor,
                                  fixture['cells'] if cells is None else cells,rounding)

    def test_actual_cpp_cells_and_exact_zero_gauge(self):
        fixture,anchor,rounding=self.fixture()
        self.assertEqual(len(self.check(fixture,anchor,rounding)),200)

    def test_shrunk_cells_world_reference_and_rounding_reject(self):
        fixture,anchor,rounding=self.fixture()
        for kind in ('mean','cell','clock','gauge','missing','cap'):
            with self.subTest(kind=kind):
                f,a,r=copy.deepcopy((fixture,anchor,rounding));world=copy.deepcopy(f['strip_mean_pva'])
                if kind=='mean':world[0][0]+=.001
                elif kind=='cell':f['cells'][0]['axis_error'][0][0]=[0.,0.]
                elif kind=='clock':f['cells'][0]['start']=.001
                elif kind=='gauge':r['delta_p'][0]=[1e-4,1e-3]
                elif kind=='missing':f['cells'].pop()
                else:f['point_bounds'][0]['physical_acceleration_cap']=-1.
                with self.assertRaises(Rejected):self.check(f,a,r,world)


if __name__=='__main__':unittest.main()
