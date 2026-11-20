"""Independent full-original-P POINT/MIX audit; never runs C++/LP/Source."""
import argparse
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import verify_recovery as base

HERE=Path(__file__).resolve().parent
DEFAULT_RECORDS=HERE/'fixtures/point_ray_records.jsonl'
FIXTURES={'current_point_ray.json':'b467afacac5f1e5a5ddc01f8eba95eba5bbc87d9a79f6ddf447212e30e5f7152',
          'point_ray_regressions.json':'173c0c6bdd50329250fe65b2f68ee3417ee0300713950f821a216529c7b5c5cf'}
BUNDLED_SHA256='85bc44fbfe1304ceedbaf56091b8a6528a595ac17ac077c4b160fc9b4deacca4'
need=base.need
number=base.number

def same(a,b):
    if type(a) is not type(b):return False
    if isinstance(a,float):return a.hex()==b.hex()
    if isinstance(a,list):return len(a)==len(b) and all(same(x,y) for x,y in zip(a,b))
    if isinstance(a,dict):return a.keys()==b.keys() and all(same(a[k],b[k]) for k in a)
    return a==b

@lru_cache(maxsize=1)
def expected():
    values={}
    for name,digest in FIXTURES.items():
        data=(HERE/'fixtures'/name).read_bytes();need(hashlib.sha256(data).hexdigest()==digest,'FIXTURE_SHA256');values[name]=json.loads(data)
    f=values['current_point_ray.json'];proof=next(p for p in f['group_record']['proofs'] if p['leaf']==f['leaf'])
    out={'saved_complete_point_390':dict(problem=f['model']['problem'],query=f['query'],proof=proof,
        witness_q=f['query']['q'],global_upper=f['group_record']['upper'],old_lower=f['group_record']['lower'])}
    for f in values['point_ray_regressions.json']:
        out[f['case']]=dict(problem=f['model']['problem'],query=f['query'],proof=f['leaf_upper_proof'],witness_q=f['actions'][-1]['q'],
            global_upper=f['group_record']['upper'],old_lower=f['group_record']['lower'],source_members=f['source_members'],
            queries=sum(r['record']=='upper' for r in f['actions']),phases=sum(r['record']=='lower' and r['phase_called'] for r in f['actions']))
    for n in [2,7]:
        for explicit in [True,False]:
            a=[0.]*(2*n*n)
            if explicit:
                for k in range(n):a[(2*k)*n+k]=1.;a[(2*k+1)*n+k]=-1.
            q=[1.]+[0.]*(n-1);name='analytic_box_'+str(n)+('_explicit' if explicit else '_implicit')
            out[name]=dict(problem=dict(columns=n,a=a,b=[1.]*(2*n)),query=dict(q=q,constant_interval=[0.,0.]),witness_q=q)
    n=7;a=[0.]*(3*n);a[2]=-1.;a[n]=1.;a[2*n+1]=1.;b=[-.6,1.,1.]
    for k in range(n):
        for sign in [1.,-1.]:
            row=[0.]*n;row[k]=sign;a.extend(row);b.append(1.)
    q=[1e308,1e308,-1e308,0.,0.,0.,0.]
    out['optional_recert_overflow']=dict(problem=dict(columns=n,a=a,b=b),query=dict(q=q,constant_interval=[0.,0.]),
        witness_q=q,original_point=[.8,.8,.8,0.,0.,0.,0.])
    return out


def audit_record(record):
    name=record['case'];need(name in expected(),'UNKNOWN_CASE');e=expected()[name]
    need(same(record['problem'],e['problem']) and same(record['q'],e['query']['q']) and
         same(record['constant_interval'],e['query']['constant_interval']),'COMPLETE_ORIGINAL_P_Q_CONSTANT_IDENTITY')
    witness_q=record.get('witness_q',record['q']);need(same(witness_q,e['witness_q']),'ORIGINAL_WITNESS_DIRECTION')
    p=record['problem'];matrix,bounds=base.rows(p)
    # A cached source-group witness was certified under witness_q. Validate that
    # value first, then independently use the same exact real point under q.
    if 'original_point' in e:
        need(same(record['lower']['witness']['point'],e['original_point']) and same(record['lower']['bound_raw'],e['original_point']) and
             record['lower']['phase_called'] is False,'OPTIONAL_OVERFLOW_RETAINS_ORIGINAL_POINT')
    point=base.lower(p,witness_q,record['lower'])
    raw=list(map(number,record['lower']['bound_raw']));need(len(raw)==p['columns'],'RAW_DIMENSION')
    need(max(base.dot(row,raw)-b for row,b in zip(matrix,bounds))<=number(1e-9),'ORIGINAL_NUMERIC_GATE')
    phase=record['lower']['phase']
    if phase is not None:need(type(phase['iterations']) is int and 0<=phase['iterations']<=100,'ORIGINAL_PHASE_BUDGET')
    proof=record['upper_proof'];ids=proof['rows'];weights=list(map(number,proof['weights']))
    need(len(ids)==len(weights) and len(set(ids))==len(ids) and
         all(type(i) is int and 0<=i<len(matrix) for i in ids) and all(w>=0 for w in weights),'ORIGINAL_NONNEGATIVE_UPPER')
    if 'proof' in e:
        need(same(ids,e['proof']['rows']) and same(proof['weights'],e['proof']['weights']) and
             same(proof['upper'],e['proof']['upper']),'UNCHANGED_ORIGINAL_UPPER')
    q=list(map(number,record['q']));constant=list(map(number,record['constant_interval']))
    residual=[v-sum((w*matrix[i][k] for i,w in zip(ids,weights)),number(0)) for k,v in enumerate(q)]
    need(len(proof['residual'])==len(q),'UPPER_RESIDUAL_DIMENSION')
    for r,outer in zip(residual,proof['residual']):base.enclosed(r,outer)
    upper=number(proof['upper']);exact_upper=constant[1]+sum((w*bounds[i] for i,w in zip(ids,weights)),number(0))+sum(map(abs,residual),number(0))
    need(upper>=exact_upper,'ORIGINAL_UPPER_BOUND')
    low=number(record['lower_bound']);exact_lower=constant[0]+base.dot(q,point)
    need(low<=exact_lower<=upper,'ORIGINAL_LOWER_BOUND')
    global_upper=number(record.get('global_upper',proof['upper']))
    if 'global_upper' in e:need(global_upper==number(e['global_upper']),'UNCHANGED_SOURCE_GLOBAL_UPPER')
    need(global_upper>=upper,'GLOBAL_UPPER_DOMINATES_CERTIFIED_SELECTED_LEAF')
    gap=global_upper-low;gate=number(1e-9)*max(number(1),abs(low));tight=gap<=gate
    if name=='saved_complete_point_390':need(low>number(e['old_lower']),'CURRENT_POINT_STRICTLY_IMPROVED')
    if name.startswith('saved_'):need(tight,'ORIGINAL_GLOBAL_GAP')
    if 'source_members' in e:
        need(same(record['source_members'],e['source_members']) and record['existing_query_calls']==e['queries'] and
             record['phase_calls']==record['original_phase_calls']==e['phases'],'ORIGINAL_TARGETED_TRANSACTION_COUNTS')
    return dict(case=name,constraints_checked=len(matrix),witness_kind=record['lower']['witness']['kind'],
        source_direction_differs=not same(witness_q,record['q']),strict_point_and_upper_pass=True,
        global_upper=float(global_upper),lower=float(low),gap=float(gap),gate=float(gate),tight=tight,
        tight_required=name.startswith('saved_'),minimum_exact_slack=float(min(b-base.dot(row,point) for row,b in zip(matrix,bounds))))


def audit_records(records):
    names=[r['case'] for r in records];need(len(names)==len(set(names)) and set(names)==set(expected()),'COMPLETE_UNIQUE_CASE_COVERAGE')
    results=[audit_record(r) for r in records]
    return dict(independent_fraction=True,no_cpp_lp_or_source_calls=True,scope='complete selected-P unit certificates; not a full Source/mission qualification',
        results=results,all_required_original_gaps_pass=all(r['tight'] for r in results if r['tight_required']),source_gate_pass=False,full_offline_goal_pass=False)


def load_records(path):
    path=Path(path);data=path.read_bytes()
    if path.resolve()==DEFAULT_RECORDS.resolve():need(hashlib.sha256(data).hexdigest()==BUNDLED_SHA256,'BUNDLED_ACTUAL_CPP_RECORD_SHA256')
    return [json.loads(line) for line in data.splitlines() if line]


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--records',required=True,type=Path);ap.add_argument('--output',required=True,type=Path);args=ap.parse_args()
    report=audit_records(load_records(args.records));args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(records=len(report['results']),all_required_original_gaps_pass=report['all_required_original_gaps_pass'])))
if __name__=='__main__':main()
