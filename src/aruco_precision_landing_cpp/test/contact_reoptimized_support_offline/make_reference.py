"""Only extract fixed, previously exact-certified references; no LP or model change."""
import argparse,hashlib,json,lzma,os
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def canonical(row):return hashlib.sha256(json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);args=p.parse_args();r=args.run.resolve();root=r.parents[1];parent=root/'build/contact_cached_basis_20261019'
    for name,h in json.loads((r/'protocol_before_code.json').read_text())['sha256'].items():assert sha(root/name)==h,name
    refs=[]
    with lzma.open(parent/'native_sparse_201_reference_21.jsonl.xz','rt')as f:
        for line in f:
            row=json.loads(line)
            if row['kind']=='query'and row['reference']is not None:
                ref=row['reference'];assert ref['valid']and ref['status']==0;refs.append({'id':row['id'],'matrix':row['matrix'],'local':row['local'],'reference_bound':ref['bound'],'old_cache_bound':row['bound'],'original_full_record_sha256':canonical(row)})
    assert len(refs)==1680
    with lzma.open(r/'reference_values.json.xz','xt',preset=1)as f:json.dump({'references':refs,'parent_raw_sha256':sha(parent/'native_sparse_201_reference_21.jsonl.xz'),'parent_exact_report_sha256':sha(parent/'independent_report.json'),'not_new_LP_results':True},f,separators=(',',':'),allow_nan=False);f.write('\n')
    with(r/'reference_values.json.xz').open('rb')as f:os.fsync(f.fileno())
if __name__=='__main__':main()
