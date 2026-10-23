"""Relocate recorded paths, then rerun the frozen evaluator on restored bytes."""
import argparse,hashlib,json,os,subprocess,sys
from pathlib import Path


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--source-run',required=True,type=Path);parser.add_argument('--work',required=True,type=Path);args=parser.parse_args();source=args.source_run.resolve();work=args.work.resolve();work.mkdir()
    protocol=json.loads((source/'evaluation_protocol_before_execution.json').read_text());suffix='src/aruco_precision_landing_cpp/test/contact_joint_strip_offline/evaluate_development.py'
    original_code=next(Path(p)for p in protocol['evaluation_source_sha256']if p.endswith(suffix));original_root=original_code.parents[4];restored_root=source.parents[1]
    relocated={}
    for name,digest in protocol['evaluation_source_sha256'].items():
        target=restored_root/Path(name).relative_to(original_root);assert sha(target)==digest;relocated[str(target)]=digest
    protocol['profiles']=str(restored_root/Path(protocol['profiles']).relative_to(original_root));protocol['evaluation_source_sha256']=relocated
    for relative in ['independent_report.json','development_prefixes/parameters.csv','development_prefixes/predictions.csv','development_stream/predictions.csv']:
        target=work/relative;target.parent.mkdir(parents=True,exist_ok=True);os.link(source/relative,target);assert sha(target)==sha(source/relative)
    with(work/'evaluation_protocol_before_execution.json').open('x')as f:json.dump(protocol,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    code=restored_root/suffix;subprocess.run([sys.executable,str(code),'--run',str(work)],check=True)
    proofs={}
    for name in ['parameter_membership.csv','errors.csv','report.json']:
        actual=work/'development_evaluation'/name;expected=source/'development_evaluation'/name;assert sha(actual)==sha(expected);proofs[name]={'sha256':sha(actual),'bytes':actual.stat().st_size}
    with(work/'replay_verified.json').open('x')as f:json.dump({'pass_':True,'source_run':str(source),'restored_input_only':True,'only_paths_relocated_all_SHA_unchanged':True,'numeric_bytes_identical':proofs},f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print('restored evaluation byte identity PASS',flush=True)


if __name__=='__main__':main()
