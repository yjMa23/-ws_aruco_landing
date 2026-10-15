"""Authenticate the original development source/proof and run actual proposed approach."""
import argparse,hashlib,json,os,subprocess,time
from pathlib import Path
PROOF='c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5'
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
p=argparse.ArgumentParser();p.add_argument('--export',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--proof',type=Path,required=True);p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
assert sha(a.proof)==PROOF;proof=json.loads(a.proof.read_text());assert proof['pass'] and proof['source_role']=='development' and not proof['new_statistical_calibration'] and not proof['new_independent_statistical_qualification'] and proof['real_H_s']==0 and not proof['runtime_qualified'] and not proof['execution_residual_qualified']
for name,key in [('metadata.json','export_metadata_sha256'),('export_result.json','export_result_sha256'),('source_validation.json','full_source_validation_sha256')]:assert sha(a.export/name)==proof[key]
result=json.loads((a.export/'export_result.json').read_text());assert result['pass'] and result['input_sha256']==proof['source_sha256']
for name,digest in result['output_sha256'].items():assert sha(a.export/name)==digest
for name,digest in proof['source_sha256'].items():assert sha(a.source/name)==digest
a.output.mkdir(parents=True,exist_ok=False);env=dict(os.environ,CONTACT_OBSERVED_EXPORT=str(a.export.resolve()),CONTACT_OBSERVED_PROOF=PROOF,PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
cmd=[str(a.binary.resolve()),'--gtest_filter=ObservedApproach.*','--gtest_output=xml:'+str((a.output/'actual.gtest.xml').resolve())];start=time.monotonic()
with (a.output/'actual.log').open('x') as f:
    proc=subprocess.Popen(cmd,cwd=a.output,env=env,stdout=f,stderr=subprocess.STDOUT);(a.output/'process.json').write_text(json.dumps({'pid':proc.pid,'command':cmd,'environment':{k:env[k] for k in ['CONTACT_OBSERVED_EXPORT','CONTACT_OBSERVED_PROOF','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS']}},indent=2)+'\n');code=proc.wait()
(a.output/'actual.result.json').write_text(json.dumps({'command':cmd,'exit_code':code,'elapsed_s':time.monotonic()-start,'binary_sha256':sha(a.binary),'proof_sha256':PROOF,'log_sha256':sha(a.output/'actual.log')},indent=2)+'\n');print((a.output/'actual.log').read_text()[-4000:]);raise SystemExit(code)
