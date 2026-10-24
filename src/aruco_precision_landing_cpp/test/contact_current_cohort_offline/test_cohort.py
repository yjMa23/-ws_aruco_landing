"""Synthetic protocol/failure/clock/numerical gates; original193 never executed by tests."""
import copy
import io
import json
import math
import os
from pathlib import Path
import queue
import tempfile
import unittest
from fractions import Fraction as F
from common import dump,need,finite_tree,same,cost_gate
import run
import reader


def inputs(path,full=False):
    refs=[]
    for axis in range(6):
        m=dict(id=axis,axis=axis,revision=0,observed=1005.,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[1.]*4),
               spec=dict(first=1005.,reference=1005.,offset=0.,amplitude=0.,frequency=0.,radius=0.,product_factor=0.,harmonic=False,scale=[.0001,.0001]))
        count=[1,1,94,1,89,89][axis] if full else 1
        models=[]
        for i in range(count):
            item=copy.deepcopy(m);item['id']=1000*axis+i;models.append(item)
        dump(path/f'axis{axis}.json',dict(axis=axis,observed=1005.,jerk=0.,models=models))
        refs.append(dict(complete=True,H_s=0,current_time=1005.,current_lower=[-.001,-.001,0.],current_upper=[.001,.001,0.],physical_jerk_cap=0.,curve=dict(kind='current_state_taylor',reference=1005.,mean_pva=[0.,0.,0.])))
    dump(path/'reference.json',dict(origin=1005.,reference=refs))


def packet(value):
    data=json.dumps(dict(record='frame',value=value),allow_nan=False,separators=(',',':')).encode();return run.cpj.MAGIC+b'\1'+len(data).to_bytes(4,'little')+data


class Protocol(unittest.TestCase):
    def capture(self,raw):
        with tempfile.TemporaryDirectory() as td:
            q=queue.Queue();p=Path(td)/'out';run.capture(0,io.BytesIO(raw),p,q);values=[]
            while not q.empty():values.append(q.get()[1])
            self.assertEqual(p.read_bytes(),raw);return values
    def test_boot_and_actual_prefix(self):self.assertEqual(self.capture(packet(dict(kind='boot',axis=0)))[0],dict(kind='boot',axis=0))
    def test_truncated(self):self.assertEqual(self.capture(run.cpj.MAGIC+b'\1\5')[0]['kind'],'capture_failure')
    def test_unknown(self):self.assertEqual(self.capture(packet(dict(kind='unrecognized')))[0]['kind'],'capture_failure')
    def test_nonfinite(self):
        for x in (float('nan'),float('inf'),-float('inf')):
            with self.assertRaises(ValueError):finite_tree(dict(x=x))
    def test_raw_negative_multiplier_rejected(self):
        m=dict(problem=dict(columns=2,a=[],b=[]));q=dict(q=[0.,0.],constant_exact='0')
        p=dict(rows=[0],weights=[-1e-15],residual=[[0.,0.],[0.,0.]],upper=0.)
        with self.assertRaises(ValueError):reader.demand.certificate(m,q,p)
    def test_residual_outer_rejected(self):
        m=dict(problem=dict(columns=2,a=[],b=[]));q=dict(q=[.1,0.],constant_exact='0')
        p=dict(rows=[],weights=[],residual=[[0.,0.],[0.,0.]],upper=1.)
        with self.assertRaises(ValueError):reader.demand.certificate(m,q,p)
    def test_full_box_compensation(self):
        m=dict(problem=dict(columns=2,a=[],b=[]));q=dict(q=[.1,0.],constant_exact='0')
        p=dict(rows=[],weights=[],residual=[[.1,.1],[0.,0.]],upper=.1)
        self.assertEqual(reader.demand.certificate(m,q,p),F(.1))
        p['upper']=math.nextafter(.1,-math.inf)
        with self.assertRaises(ValueError):reader.demand.certificate(m,q,p)
    def test_strict_point_uses_every_row(self):
        m=dict(problem=dict(columns=2,a=[1.,0.],b=[.1]))
        with self.assertRaises(ValueError):reader.demand.strict(m,[F(.1)+F(1,10**20),F(0)])
    def test_all_clock_samples_and_exact_limits(self):
        t=dict(query_delivery_ms=25.,startup_to_all_boot_ms=5.,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None)
        c=dict(parent_including_report_fsync_ms=450.)
        self.assertTrue(cost_gate(t,c));t['query_delivery_ms']=25.000001;self.assertFalse(cost_gate(t,c))
        for bad in (None,True,-1.,float('nan')):
            t['query_delivery_ms']=bad
            with self.assertRaises(ValueError):cost_gate(t,c)
        t['query_delivery_ms']=25.;c['parent_including_report_fsync_ms']=29.
        with self.assertRaises(ValueError):cost_gate(t,c)
        c['parent_including_report_fsync_ms']=450.;t['command_adoption_ms']=0.
        with self.assertRaises(ValueError):cost_gate(t,c)
    def test_representation_types(self):self.assertFalse(same(dict(x=1.),dict(x=1)));self.assertFalse(same(dict(x=0.),dict(x=-0.)))


class Native(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build=Path(os.environ['COHORT_BUILD']);need((cls.build/'cohort_worker').is_file(),'COHORT_BUILD executable required')
    def test_cold_synthetic_all_groups_and_comparison(self):
        # Coordinator retains its original fixed1650 gate, so use native worker directly here.
        import subprocess
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);inputs(p)
            r=subprocess.run([str(self.build/'cohort_worker'),str(p/'axis0.json')],input=b'START\n',capture_output=True,timeout=5.)
            self.assertEqual(r.returncode,0,r.stderr);records=[v for tag,payload,v in run.cpj.records(io.BytesIO(r.stdout))]
            self.assertEqual(records[-1]['value']['groups'],6);self.assertEqual(records[-1]['value']['obligations'],6)
            self.assertEqual(len([r for r in records if r['record']=='group']),6)
            formed=records[-1]['value']['formed'];ref=json.loads((p/'reference.json').read_bytes())
            dump(p/'compare.json',dict(origin=1005.,reference=ref['reference'],axes=[formed]*6))
            c=subprocess.run([str(self.build/'cohort_compare'),str(p/'compare.json')],capture_output=True,timeout=5.)
            self.assertEqual(c.returncode,0,c.stderr);comp=json.loads(c.stdout)
            for name in ('old','own','held'):reader.window(comp[name],ref['reference'] if name=='old' else [formed]*6,1005.,ref['reference'] if name=='held' else None)
            bad=copy.deepcopy(comp['held']);bad['cells'][0]['axis_error'][0][0]=[0.,0.]
            with self.assertRaises(ValueError):reader.window(bad,[formed]*6,1005.,ref['reference'])
    def test_coordinator_complete_synthetic1650_writes_all_summary_fields(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);inputs(p,full=True);r=run.execute(self.build/'cohort_worker',self.build/'cohort_compare',p,p/'result')
            self.assertEqual(r['completed_axes'],6);self.assertEqual(r['failures'],[]);self.assertEqual(r['exits'],[0]*6)
            self.assertEqual([v['axis'] for v in r['axes']],list(range(6)));self.assertTrue((p/'result/transaction.json').is_file())
            self.assertTrue((p/'result/comparison.json').is_file());self.assertGreater(r['query_delivery_ms'],0.);self.assertIsNone(r['command_adoption_ms'])
    def test_coordinator_partial_synthetic_keeps_failed_axis_and_summary(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);inputs(p);a=json.loads((p/'axis5.json').read_bytes());a['models'][0]['observed']=1006.
            (p/'axis5.json').write_text(json.dumps(a));r=run.execute(self.build/'cohort_worker',self.build/'cohort_compare',p,p/'result')
            self.assertEqual(r['completed_axes'],5);self.assertEqual(len(r['failures']),1);self.assertIsNone(r['query_delivery_ms'])
            self.assertFalse((p/'result/comparison.json').exists());self.assertEqual([v['axis'] for v in r['axes']],list(range(5)))
    def test_coordinator_wrong_boot_axis_keeps_report_and_raw(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);inputs(p);a=json.loads((p/'axis5.json').read_bytes());a['axis']=0
            (p/'axis5.json').write_text(json.dumps(a));r=run.execute(self.build/'cohort_worker',self.build/'cohort_compare',p,p/'result')
            self.assertTrue(r['failures']);self.assertIsNone(r['query_delivery_ms']);self.assertTrue((p/'result/transaction.json').is_file())
            with (p/'result/axis5.cpj').open('rb') as f:first=next(run.cpj.records(f))[2]
            self.assertEqual(first['value']['axis'],0)
    def test_wrong_start_keeps_failure(self):
        import subprocess
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);inputs(p);r=subprocess.run([str(self.build/'cohort_worker'),str(p/'axis0.json')],input=b'wrong\n',capture_output=True,timeout=5.)
            self.assertEqual(r.returncode,1);records=[v for tag,payload,v in run.cpj.records(io.BytesIO(r.stdout))]
            self.assertEqual(records[-1]['value']['kind'],'failure');self.assertEqual(records[-1]['value']['group'],0)
    def test_invalid_model_stops_without_source_claim(self):
        import subprocess
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);inputs(p);data=json.loads((p/'axis0.json').read_bytes());data['models'][0]['observed']=1006.;dump(p/'invalid.json',data)
            r=subprocess.run([str(self.build/'cohort_worker'),str(p/'invalid.json')],input=b'START\n',capture_output=True,timeout=5.)
            self.assertEqual(r.returncode,1);records=[v for tag,payload,v in run.cpj.records(io.BytesIO(r.stdout))];self.assertEqual(records[-1]['value']['kind'],'failure')


class ActualWitnessChoice(unittest.TestCase):
    def setUp(self):
        import lzma
        self.x=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/witness_choice_failure.json.xz').read_bytes()))
    def test_actual_failure_is_not_tight_and_has_full_residual_certificate(self):
        x=self.x;reader.demand.upper(x['model'],x['query'],x['upper']);reader.demand.lower(x['model'],x['query'],x['lower'])
        reader.demand.certificate(x['model'],x['query'],x['proof']);g=x['group']
        self.assertFalse(g['tight']);self.assertGreater(F(g['upper'])-F(g['lower']),F(1e-9));self.assertEqual(x['failure']['reason'],'COHORT_NOT_TIGHT')
    def test_ignored_actual_native_point_is_strict_and_tight_only_in_readonly_evaluation(self):
        import diagnose
        x=self.x;p=x['model']['problem'];native=x['upper']['raw']['backend']['primal'];selected=x['upper']['numeric']
        self.assertNotEqual(native,selected);self.assertTrue(diagnose.numeric(p,native));self.assertLess(max(diagnose.residuals(p,native)),0)
        v=F(x['query']['constant_exact'])+sum((F(a)*F(b) for a,b in zip(x['query']['q'],native)),F(0))
        self.assertLess(F(x['group']['upper'])-v,F(1e-9));self.assertEqual(x['lower']['bound_raw'],selected)
        self.assertGreater(v-F(x['group']['lower']),F(9e-5))
    def test_integer_strict_actual_point_independent_of_fraction(self):
        import integer_reader
        x=self.x;ip=integer_reader.ip;ip.strict(x['model']['problem'],list(map(ip.dyadic,x['upper']['raw']['backend']['primal'])))
        report=ip.audit(dict(models=[x['model']]),[x['lower']]);self.assertEqual(report['lower_requests_checked'],1)
    def test_negative_fixture_weight_is_rejected(self):
        x=self.x;p=copy.deepcopy(x['proof']);p['weights'][0]=-1e-30
        with self.assertRaises(ValueError):reader.demand.certificate(x['model'],x['query'],p)


if __name__=='__main__':unittest.main()
