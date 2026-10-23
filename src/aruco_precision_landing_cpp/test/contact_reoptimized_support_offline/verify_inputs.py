"""Independent field-for-field compact reference audit against qualified full raw."""
import argparse,hashlib,json,lzma,os
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):
    with lzma.open(p,'rt')as f:return json.load(f)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1];parent=root/'build/contact_cached_basis_20261019';data=read(r/'reference_values.json.xz');assert data['not_new_LP_results']and data['parent_raw_sha256']==sha(parent/'native_sparse_201_reference_21.jsonl.xz');assert data['parent_exact_report_sha256']==sha(parent/'independent_report.json');report=json.loads((parent/'independent_report.json').read_text());assert report['independent_exact_checks_pass']and report['valid_reference_exact_certificates']==1680;assert json.loads((parent/'restored_proofs.json').read_text())['pass_'];i=0
    with lzma.open(parent/'native_sparse_201_reference_21.jsonl.xz','rt')as f:
        for line in f:
            row=json.loads(line)
            if row['kind']!='query'or row['reference']is None:continue
            item=data['references'][i];i+=1;assert item['id']==row['id']and item['matrix']==row['matrix']and item['local']==row['local'];assert item['reference_bound']==row['reference']['bound']and item['old_cache_bound']==row['bound'];raw=json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False).encode();assert hashlib.sha256(raw).hexdigest()==item['original_full_record_sha256']
    assert i==1680
    for name in ['fixtures.json.xz','fixtures.txt.xz']:assert sha(r/name)==sha(parent/name)
    with(r/'verified_input_receipt.json').open('x')as f:json.dump({'pass_':True,'all1680_reference_records_field_identical':True,'all16080_query_and40_matrix_actual_input_bytes_identical':True,'no_GT_or_new_LP':True,'source_parent_report_sha256':data['parent_exact_report_sha256'],'source_parent_raw_sha256':data['parent_raw_sha256'],'compact_reference_sha256':sha(r/'reference_values.json.xz')},f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
if __name__=='__main__':main()
