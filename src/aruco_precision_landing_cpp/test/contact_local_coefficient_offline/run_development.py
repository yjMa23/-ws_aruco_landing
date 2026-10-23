"""Frozen one-pass all20 native derivative enclosure; no GT/control/test generation."""
import argparse,hashlib,json,lzma,os,time
from pathlib import Path
from local_enclosure import refine_axis,forecasts


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,value,compressed=False):
    with(lzma.open(p,'xt',preset=1)if compressed else p.open('x'))as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')
    with p.open('rb')as f:os.fsync(f.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for freeze in ['protocol_before_code.json','implementation_freeze.json']:
        for name,digest in load(r/freeze)['sha256'].items():assert sha(root/name)==digest,name
    parent=root/'build/contact_retained_halfspace_20261019';index=load(parent/'development_index.json');output=r/'cases';output.mkdir();records=[];start=time.monotonic()
    for entry in index['cases']:
        directory=output/entry['case'];directory.mkdir();source=parent/'cases'/entry['case'];job=load(source/'input.json');assert sha(source/'input.json')==entry['input_sha256'];save(directory/'input.json',job);axes=[];timings=[];case_start=time.monotonic()
        for axis in range(6):
            path=source/('axis'+str(axis)+'.json.xz');assert sha(path)==entry['axis_result_sha256'][path.name];old=load(path);before=time.monotonic();result=refine_axis(job['axes'][axis],old,job['origin']);math_end=time.monotonic();axes.append(result);target=directory/path.name;save(target,result,True);ended=time.monotonic();timings.append({'axis':axis,'math_s':math_end-before,'serialize_compress_fsync_s':ended-math_end,'through_result_s':ended-before});print(json.dumps({'case':entry['case'],'axis':axis,'complete':result['complete'],'parent_leaves':len(old['leaves']),'new_kept':len(result.get('kept',[])),'through_result_s':ended-before}),flush=True)
        summary={'case':entry['case'],'episode':entry['episode'],'tick':entry['tick'],'origin':job['origin'],'complete':all(x['complete']for x in axes),'forecasts':forecasts(axes,job['origin']),'timings':timings,'elapsed_s':time.monotonic()-case_start,'input_sha256':sha(directory/'input.json'),'parent_case_input_sha256':entry['input_sha256'],'axis_sha256':{p.name:sha(p)for p in sorted(directory.glob('axis*.json.xz'))},'H_s':0,'landing_success':None,'not_actual_body_relative_or_execution_qualified':True};save(directory/'summary.json',summary);records.append(summary)
    complete=all(x['complete']for x in records);save(r/'development_index.json',{'cases':records,'complete':complete,'wall_s':time.monotonic()-start,'GT_read':False,'H_s':0,'landing_success':None});print(json.dumps({'cases':len(records),'complete':complete}),flush=True)
    if not complete:raise SystemExit(1)


if __name__=='__main__':main()
