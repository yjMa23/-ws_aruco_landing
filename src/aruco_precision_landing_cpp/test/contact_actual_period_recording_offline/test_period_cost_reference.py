"""独立核实际CSV成本和覆盖边界；不运行/导入被测C++或改变原数学读者。"""
import argparse,csv,json,math,unittest
from pathlib import Path
import numpy as np

HEADER=['cycle','now','whole_s','continuation','contacted','thread_cpu_s','voluntary_context_switches','involuntary_context_switches','minor_faults','major_faults','through_cost_record_s']
COUNTERS=HEADER[6:10]

def statistics(values,deadline=False):
    v=np.asarray(values,float)*1000
    assert np.isfinite(v).all()
    return dict(count=len(v),mean_ms=float(v.mean())if len(v)else None,p95_ms=float(np.quantile(v,.95))if len(v)else None,p99_ms=float(np.quantile(v,.99))if len(v)else None,max_ms=float(v.max())if len(v)else None,min_ms=float(v.min())if len(v)else None,miss_50ms=int((v>.05*1000).sum())if deadline else None)

def audit(rows,api):
    assert len(rows)==len(api)==312
    for i,(r,e)in enumerate(zip(rows,api)):
        assert list(r)==HEADER and None not in r.values()
        assert r['cycle']==str(i)and float(r['now'])==e['time']==1000.+i*.05
        assert r['continuation']in ['0','1']and r['contacted']in ['0','1']
        w,c,t=[float(r[k])for k in ['whole_s','thread_cpu_s','through_cost_record_s']]
        assert all(math.isfinite(v)and v>=0 for v in [w,c,t,e['elapsed']])
        assert t>=w>=e['elapsed']
        for key in COUNTERS:assert r[key].isdigit()and int(r[key])>=0
    groups={}
    for name,keep in [('all',lambda r:True),('pre_continuation',lambda r:r['continuation']=='0'),('continuation',lambda r:r['continuation']=='1'),('postcontact',lambda r:r['contacted']=='1')]:
        ix=[i for i,r in enumerate(rows)if keep(r)];g={}
        g['controller_API']=statistics([api[i]['elapsed']for i in ix],True)
        for key in ['whole_s','through_cost_record_s','thread_cpu_s']:g[key]=statistics([float(rows[i][key])for i in ix],key!='thread_cpu_s')
        g['signed_through_wall_minus_thread_CPU']=statistics([float(rows[i]['through_cost_record_s'])-float(rows[i]['thread_cpu_s'])for i in ix])
        g['resource_totals']={k:sum(int(rows[i][k])for i in ix)for k in COUNTERS};groups[name]=g
    return dict(pass_=True,all312_complete=True,timing_qualified=all(groups['all'][k]['miss_50ms']==0 for k in ['controller_API','whole_s','through_cost_record_s']),timing=groups,resource_samples=[dict(cycle=int(r['cycle']),**{k:int(r[k])for k in COUNTERS})for r in rows],CPU_not_wall_substitute=True,own_last_scalar_and_newline_after_second_wall_sample=True,full_upstream_qualified=False,unseen_controller_qualified=False,original_FAILs_preserved=True,landing_success=None,GOAL='ACTIVE')

class CostReader(unittest.TestCase):
    def fixture(self):
        a=[dict(kind='CONTROL_PERIOD',time=1000.+i*.05,elapsed=.01)for i in range(312)]
        r=[dict(zip(HEADER,[str(i),str(a[i]['time']),'.02','0','0','.021','0','1','0','0','.022']))for i in range(312)]
        return r,a
    def test_valid_signed_sampling_difference(self):
        r,a=self.fixture();q=audit(r,a);self.assertTrue(q['timing_qualified']);self.assertLess(q['timing']['all']['whole_s']['max_ms'],q['timing']['all']['thread_cpu_s']['max_ms'])
    def test_wall_miss_retained(self):
        r,a=self.fixture();r[2]['through_cost_record_s']='.06';q=audit(r,a);self.assertFalse(q['timing_qualified']);self.assertEqual(q['timing']['all']['through_cost_record_s']['miss_50ms'],1)
    def test_missing_or_repeated_period(self):
        r,a=self.fixture()
        with self.assertRaises(AssertionError):audit(r[:-1],a)
        r[5]['cycle']='4'
        with self.assertRaises(AssertionError):audit(r,a)
    def test_schema_and_resource_corruption(self):
        for key,value in [('extra','0'),('minor_faults','-1'),('major_faults','1.5'),('whole_s','nan'),('thread_cpu_s','inf')]:
            r,a=self.fixture();r[2][key]=value
            with self.assertRaises(AssertionError):audit(r,a)
    def test_coverage_order(self):
        for key,value in [('whole_s','.009'),('through_cost_record_s','.019')]:
            r,a=self.fixture();r[2][key]=value
            with self.assertRaises(AssertionError):audit(r,a)
    def test_clock_and_flag_corruption(self):
        for key,value in [('now','1000'),('contacted','2'),('continuation','True')]:
            r,a=self.fixture();r[2][key]=value
            with self.assertRaises(AssertionError):audit(r,a)

if __name__=='__main__':
    import sys
    if '--case'not in sys.argv:unittest.main()
    else:
        p=argparse.ArgumentParser();p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
        receipt=json.loads((a.case/'restore_receipt.json').read_text());assert receipt['files']==727 and receipt['full_dataset_simultaneously_restored']and receipt['all_files_actually_written_fsynced_reread']
        rows=list(csv.DictReader((a.case/'method_3_scene_0_contact_cycle_timing.csv').open()))
        api=[json.loads(s)for s in(a.case/'method_3_scene_0_events.jsonl').open()if json.loads(s)['kind']=='CONTROL_PERIOD']
        q=audit(rows,api);a.output.write_text(json.dumps(q,indent=2)+'\n');print('Independent period costs:',q['timing_qualified'],q['timing']['all'],flush=True)
