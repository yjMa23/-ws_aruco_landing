"""Authenticate the separately sealed development proof/source/export before its actual consumer."""
import argparse,hashlib,json,os,subprocess,time
from pathlib import Path
PROOF='c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5'
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
parser=argparse.ArgumentParser();parser.add_argument('--export',type=Path,required=True);parser.add_argument('--source',type=Path,required=True);parser.add_argument('--proof',type=Path,required=True);parser.add_argument('--binary',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
assert sha(args.proof)==PROOF;proof=json.loads(args.proof.read_text());assert proof['pass'] and proof['source_role']=='development' and not proof['new_statistical_calibration'] and not proof['new_independent_statistical_qualification'] and proof['real_H_s']==0 and not proof['runtime_qualified'] and not proof['execution_residual_qualified']
for name,key in [('metadata.json','export_metadata_sha256'),('export_result.json','export_result_sha256'),('source_validation.json','full_source_validation_sha256')]:assert sha(args.export/name)==proof[key]
result=json.loads((args.export/'export_result.json').read_text());assert result['pass'] and result['input_sha256']==proof['source_sha256']
for name,digest in result['output_sha256'].items():assert sha(args.export/name)==digest
for name,digest in proof['source_sha256'].items():assert sha(args.source/name)==digest
args.output.mkdir(parents=True,exist_ok=False);env=dict(os.environ,CONTACT_OBSERVED_EXPORT=str(args.export.resolve()),CONTACT_OBSERVED_PROOF=PROOF,PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
command=[str(args.binary.resolve()),'--gtest_filter=ControllerPrediction.*','--gtest_output=xml:'+str((args.output/'actual.gtest.xml').resolve())];begin=time.monotonic()
with (args.output/'actual.log').open('x') as f:
    proc=subprocess.Popen(command,cwd=args.output,env=env,stdout=f,stderr=subprocess.STDOUT);(args.output/'process.json').write_text(json.dumps({'pid':proc.pid,'command':command,'environment':{k:env[k] for k in ['CONTACT_OBSERVED_EXPORT','CONTACT_OBSERVED_PROOF','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS']}},indent=2)+'\n');code=proc.wait()
(args.output/'actual.result.json').write_text(json.dumps({'command':command,'exit_code':code,'elapsed_s':time.monotonic()-begin,'binary_sha256':sha(args.binary),'proof_sha256':PROOF,'log_sha256':sha(args.output/'actual.log')},indent=2)+'\n');print((args.output/'actual.log').read_text()[-4000:]);raise SystemExit(code)
