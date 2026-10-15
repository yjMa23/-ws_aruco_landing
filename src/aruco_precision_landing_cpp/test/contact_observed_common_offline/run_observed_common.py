#!/usr/bin/env python3
"""Verified source preflight and one actual finite-task invocation, no source mutation."""
import argparse
import hashlib
import json
import os
import subprocess
import time
from pathlib import Path

PROOF_SHA='bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b'
def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
 return h.hexdigest()
def save(path,value):
 with path.open('x') as f:json.dump(value,f,indent=2);f.write('\n')
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--export',type=Path,required=True);parser.add_argument('--proof',type=Path,required=True)
parser.add_argument('--binary',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args();assert sha(args.proof)==PROOF_SHA
proof=json.loads(args.proof.read_text());assert proof['pass'] and proof['real_H_s']==0 and not proof['runtime_qualified'] and not proof['execution_residual_qualified']
assert sha(args.export/'export_result.json')==proof['export_result_sha256']
export=json.loads((args.export/'export_result.json').read_text());assert export['pass']
for name,digest in export['output_sha256'].items():assert sha(args.export/name)==digest,name
assert sha(args.export/'metadata.json')==proof['export_metadata_sha256']
metadata=json.loads((args.export/'metadata.json').read_text());assert metadata['source_sha256']==proof['source_sha256']
args.output.mkdir(parents=True,exist_ok=False)
env=dict(os.environ,CONTACT_OBSERVED_EXPORT=str(args.export.resolve()),CONTACT_OBSERVED_PROOF=PROOF_SHA,
         PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
which=('ObservedForecastBinding.*' if args.binary.name=='observed_forecast_binding_test' else
       'ObservedNominalMission.*' if args.binary.name=='observed_nominal_common_test' else
       'ObservedCommonSource.*' if args.binary.name=='observed_common_source_test' else 'ObservedCommonMission.*')
command=[str(args.binary.resolve()),'--gtest_filter='+which,'--gtest_output=xml:'+str((args.output/'actual.gtest.xml').resolve())]
begin=time.monotonic()
with (args.output/'actual.log').open('x') as f:
 p=subprocess.Popen(command,cwd=args.output,env=env,stdout=f,stderr=subprocess.STDOUT)
 save(args.output/'process.json',{'pid':p.pid,'command':command,'environment':{k:env[k] for k in ('CONTACT_OBSERVED_EXPORT','CONTACT_OBSERVED_PROOF','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS')}})
 code=p.wait()
save(args.output/'actual.result.json',{'command':command,'exit_code':code,'elapsed_s':time.monotonic()-begin,
    'source_export_result_sha256':sha(args.export/'export_result.json'),'derived_proof_sha256':PROOF_SHA,'binary_sha256':sha(args.binary),'log_sha256':sha(args.output/'actual.log')})
print((args.output/'actual.log').read_text()[-2500:]);raise SystemExit(code)
