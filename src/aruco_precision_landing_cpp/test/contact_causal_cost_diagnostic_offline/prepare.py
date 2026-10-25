"""Derive an instrumented external copy; reject any drift before creating output."""
import argparse,hashlib,json,shutil,subprocess
from pathlib import Path
AXIS='contact_persistent_forest_offline/persistent_axis.cpp'
WORKER='contact_owned_source_offline/worker.cpp'
COORDINATOR='contact_owned_source_offline/run.py'
EXPECTED={AXIS:'d77c0ecf55d61f5a2963354bcdfcddf4a6b71f7f9e9c21d4b00479d3e2a0fd0a',WORKER:'b86e00a0a758d0a309d3c79157039477b451dd0b678f057d1ff71420f536ca37',COORDINATOR:'f3403efb353d879c0300b2b692565bdd06265ab003ea39d560323f2754339049'}
HEADER='#include "../contact_causal_cost_diagnostic_offline/cost.hpp"\nnamespace cd=aruco_precision_landing_cpp::causal_cost_diagnostic;\n'
BUILD_REF='91eed4f4e3234443e8ad337c7c30cbbc8babc5cf'
BUILD_FIXTURES=('src/aruco_precision_landing_cpp/test/contact_query_slot_offline/fixtures/backend_matrix0.txt','src/aruco_precision_landing_cpp/test/contact_query_slot_offline/fixtures/backend_matrix0_provenance.json')
INSERTS={
 AXIS:[('#include "persistent_axis.hpp"\n',HEADER),('Json result_json(const query_slot_offline::Result & r,const std::vector<double> & q)\n{','\n  cd::Scope diagnostic(cd::ResultJson);'),('Json Axis::certificate_record(Leaf & l,const std::vector<Json> & results)\n{','\n  cd::Scope diagnostic(cd::Certificate);'),('Json Axis::predict_bounds(double origin,bool proof,bool current_state)\n{','\n  cd::Prediction diagnostic_phase;'),('auto r=l.support->support(18+2*j+k,q);','cd::support(false,r);'),('auto r=l.support->support(2*(3*d+k)+(sign==1),q);','cd::support(true,r);')],
 WORKER:[('#include "merge.hpp"\n',HEADER),('void emit(Json value,bool flush=false)\n{','\n  cd::Scope diagnostic(value.at("record")=="event"?cd::EventEmit:cd::OtherEmit);'),('const auto received=now();','cd::reset();'),('[&](Json e){','cd::Scope diagnostic(cd::Callback);'),('{"models",hashes},{"source_gate_pass",false}',',{"causal_cost_diagnostic",cd::snapshot()}')]
}
QUERY_BEGIN='            if i == 193 and query_start is None and ready('
QUERY_END='            try:\n                take(inbox.get('

def need(ok,why):
    if not ok:raise ValueError(why)

def insert(text,needle,addition):
    need(text.count(needle)==1,'unique patch anchor '+needle)
    return text.replace(needle,needle+addition,1)

def transform(relative,data):
    need(relative in EXPECTED and hashlib.sha256(data).hexdigest()==EXPECTED[relative],'frozen source SHA '+relative)
    text=data.decode()
    if relative in INSERTS:
        for needle,addition in INSERTS[relative]:text=insert(text,needle,addition)
    else:
        need(text.count(QUERY_BEGIN)==text.count(QUERY_END)==1,'unique query dispatch block')
        first=text.index(QUERY_BEGIN);last=text.index(QUERY_END,first);text=text[:first]+'            # Diagnostic only: no frontier or merge dispatch.\n'+text[last:]
    return text.encode()

def recover_build_files(repository,source):
    prefix='src/aruco_precision_landing_cpp/test/';out={}
    names=subprocess.check_output(['git','-C',str(repository),'ls-tree','-r','--name-only',BUILD_REF]).decode().splitlines()
    for name in names:
        python_input=name.startswith(prefix+'contact')and name.endswith('.py')
        if not((name.startswith(prefix+'contact')and name.endswith('/CMakeLists.txt'))or name in BUILD_FIXTURES or python_input):continue
        target=source/name
        if (name not in BUILD_FIXTURES and not python_input and not target.parent.is_dir())or target.exists():continue
        out[name]=subprocess.check_output(['git','-C',str(repository),'show',BUILD_REF+':'+name])
    need(prefix+'contact_owned_source_offline/CMakeLists.txt'in out,'original missing build dependency recovered')
    need(all(n in out or(source/n).exists()for n in BUILD_FIXTURES),'original fixture closure')
    return out

def prepare(source,destination,repository):
    need(not destination.exists(),'new output directory required')
    test=source/'src/aruco_precision_landing_cpp/test';patched={n:transform(n,(test/n).read_bytes())for n in EXPECTED}
    here=Path(__file__).resolve().parent;files=['CMakeLists.txt','cost.hpp','cost_test.cpp','quantize.cpp']
    additions={n:(here/n).read_bytes()for n in files};need(not(test/here.name).exists(),'new diagnostic module must not shadow frozen source')
    build_files=recover_build_files(repository,source)
    # All semantic validation finishes before creating the external copy. Failed
    # validation leaves no output; an I/O failure is retained rather than cleaned.
    shutil.copytree(source,destination,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    target=destination/'src/aruco_precision_landing_cpp/test'
    for n,data in patched.items():(target/n).write_bytes(data)
    for n,data in build_files.items():
        p=destination/n;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(data)
    module=target/here.name;module.mkdir()
    for n,data in additions.items():(module/n).write_bytes(data)
    manifest={n:dict(original_sha256=EXPECTED[n],instrumented_sha256=hashlib.sha256(data).hexdigest(),change='insert_only_diagnostic'if n in INSERTS else'remove_only_frontier_merge_dispatch')for n,data in patched.items()}
    (destination/'diagnostic_overlay.json').write_text(json.dumps(dict(patches=manifest,recovered_build_ref=BUILD_REF,recovered_build_files={n:hashlib.sha256(data).hexdigest()for n,data in build_files.items()},original_default_not_modified=True,source=str(source),new_model_or_math=False),indent=2)+'\n')
    return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--repository',type=Path,required=True);a=p.parse_args();prepare(a.source.resolve(),a.output.resolve(),a.repository.resolve())
