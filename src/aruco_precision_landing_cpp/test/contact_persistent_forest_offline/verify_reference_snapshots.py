"""Exact parent identity, reference and all continuous intervals before development GT."""
import argparse,json,lzma,hashlib,os
from pathlib import Path
from verify_stream import check_continuous
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);r=p.parse_args().run.resolve();root=r.parents[1]
    for name,h in load(r/'reference_independent_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==h,name
    assert sha(r/'native_raw.jsonl.xz')==load(r/'native_wrapper.json')['raw_sha256'];parents=load(r/'reference_parent_manifest.json')['parents'];counts={'continuous_derivative_intervals':0,'continuous_snapshots':0,'unchanged_parent_axis_fields':0};snapshots=r/'snapshots';snapshots.mkdir()
    with lzma.open(r/'native_raw.jsonl.xz','rt')as data:
        for parent in parents:
            source=Path(parent['path']);assert sha(source)==parent['sha256'];before=load(source);frame=json.loads(next(data));assert frame['reference_only_replay']and frame['episode']==before['episode']and frame['tick']==before['tick']and frame['origin']==before['origin']
            for a,b in zip(frame['axes'],before['axes']):
                for key in ['lower','upper','physical_derivative_cap456','retained','complete','H_s']:assert a[key]==b[key];counts['unchanged_parent_axis_fields']+=1
            check_continuous(frame,counts)
            with lzma.open(snapshots/(str(frame['episode'])+'_'+str(frame['tick'])+'.json.xz'),'xt',preset=1)as out:json.dump(frame,out,separators=(',',':'));out.write('\n')
            print('REFERENCE_SNAPSHOT_MATH_PASS',frame['episode'],frame['tick'],flush=True)
        assert not data.readline()
    with(r/'independent_report.json').open('x')as out:json.dump({'pass_math':True,'counts':counts,'GT_read':False,'parent_physical_supports_not_changed':True,'reference_only_not_full3005_source_or_actual_window':True,'H_s':0},out,indent=2);out.write('\n');out.flush();os.fsync(out.fileno())
if __name__=='__main__':main()
