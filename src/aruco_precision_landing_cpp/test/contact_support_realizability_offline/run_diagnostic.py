"""One fixed40 support-leaf audit against immutable parent results."""
import argparse,csv,hashlib,json,lzma,os,time
from pathlib import Path
from realizability import F,I,EnclosureFailure,inspect


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,value,compressed=False):
    with(lzma.open(p,'xt',preset=1)if compressed else p.open('x'))as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')
    with p.open('rb')as f:os.fsync(f.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for freeze in ['protocol_before_code.json','implementation_freeze.json']:
        for name,digest in json.loads((r/freeze).read_text())['sha256'].items():assert sha(root/name)==digest,name
    parent=root/'build/contact_retained_halfspace_20261019';index=json.loads((parent/'development_index.json').read_text());raw=list(csv.DictReader((parent/'inputs/observations.csv').open()));records=[];start=time.monotonic()
    for case in index['cases']:
        d=parent/'cases'/case['case'];job=json.loads((d/'input.json').read_text());assert sha(d/'input.json')==case['input_sha256'];file=d/'axis2.json.xz';assert sha(file)==case['axis_result_sha256'][file.name]
        with lzma.open(file,'rt')as f:axis=json.load(f)
        assert axis['complete'];selected_raw=[x for x in raw if x['episode']==case['episode']and x['available']=='1'and int(x['tick'])<=case['tick']];assert [float(x['time_s'])for x in selected_raw]==job['axes'][2]['times']
        for sign in [-1.,1.]:
            begun=time.monotonic();leaf=min(axis['leaves'],key=lambda i:axis['nodes'][i]['support'][0]['lower'])if sign<0 else max(axis['leaves'],key=lambda i:axis['nodes'][i]['support'][0]['upper']);node=axis['nodes'][leaf];spec=dict(node['spec'],interval=node['interval']);record={'case':case['case'],'episode':case['episode'],'tick':case['tick'],'sign':sign,'leaf_index':leaf,'spec':spec,'origin':job['origin'],'source_value_limit':node['support'][0]['lower'if sign<0 else'upper'],'source_case_input_sha256':case['input_sha256'],'source_axis_sha256':sha(file)}
            try:record.update(inspect(job['axes'][2],spec,job,selected_raw,sign))
            except EnclosureFailure as e:record.update(status='OPERATIONAL_FAILURE',failure=e.details)
            record['elapsed_s']=time.monotonic()-begun;records.append(record);print(json.dumps({k:record.get(k)for k in ['case','sign','status','scalar_candidate_certified','elapsed_s']}),flush=True)
    assert len(records)==40;save(r/'records.json.xz',{'records':records,'GT_read':False,'H_s':0},True);pairs=[]
    for first,second in zip(records[::2],records[1::2]):
        pair={'case':first['case'],'both_scalar_candidates_certified':first.get('scalar_candidate_certified',False)and second.get('scalar_candidate_certified',False)}
        if pair['both_scalar_candidates_certified']:
            separation=I(*second['future_curve_interval'])-I(*first['future_curve_interval']);pair.update(separation_interval_m=[float(separation.lo),float(separation.hi)],fixed_origin_visual_scalar_10mm_obstruction=bool(float(separation.lo)>.010))
        pairs.append(pair)
    save(r/'summary.json',{'identities':40,'exact_outer_points':sum(x['status']=='EXACT_FEASIBLE_OUTER_POINT'for x in records),'certified_scalar_candidates':sum(x.get('scalar_candidate_certified',False)for x in records),'operational_failures':sum(x['status']in ['OPERATIONAL_FAILURE','INVALID_NUMERIC_PROPOSAL']for x in records),'pairs':pairs,'wall_s':time.monotonic()-start,'not_full_world_all_times_or_control_impossibility':True,'GT_read':False,'H_s':0,'landing_success':None});print('fixed40 diagnostic terminal',flush=True)


if __name__=='__main__':main()
