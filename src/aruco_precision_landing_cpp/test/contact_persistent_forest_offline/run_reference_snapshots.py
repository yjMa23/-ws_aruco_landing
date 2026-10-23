"""Reference-only replay of the same20 proven development snapshots; no new LP or GT."""
import argparse,json,lzma,os,subprocess,time,hashlib
from pathlib import Path
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--parent',type=Path,required=True);p.add_argument('--raw-output',type=Path,required=True);a=p.parse_args();r=a.run.resolve();root=r.parents[1];parent=a.parent.resolve()
    assert load(parent/'independent_report.json')['pass_math']and load(parent/'protocol_before_stream.json')['same_original3005_development_only'];frozen=load(parent/'output_freeze.json')['sha256'];inputs=[];parents=[]
    for source in sorted((parent/'snapshots').glob('*.json.xz')):
        assert sha(source)==frozen[str(source.relative_to(parent))];frame=load(source);parents.append({'path':str(source),'sha256':sha(source),'episode':frame['episode'],'tick':frame['tick']});frame.pop('continuous')
        for key in ['parse_s','append_s','initialize_s','predict_s','continuous_s']:frame.pop(key,None)
        for axis in frame['axes']:
            for key in ['whole_s','calls','cached','backend_calls','failures','nominal']:axis.pop(key,None)
        inputs.append(frame)
    assert len(inputs)==20;save(r/'reference_parent_manifest.json',{'parents':parents,'development_only':True,'no_current_LP_or_Ground_Truth':True});data=''.join(json.dumps(x,separators=(',',':'))+'\n'for x in inputs).encode()
    with lzma.open(r/'reference_inputs.jsonl.xz','xb',preset=1)as out:out.write(data)
    binary=r/'native/export_reference_snapshots';files=dict(load(parent/'implementation_freeze.json')['sha256']);files={name:sha(root/name)for name in files};files[str(Path(__file__).resolve().relative_to(root))]=sha(Path(__file__));extra=Path('src/aruco_precision_landing_cpp/test/contact_native_continuous_offline')
    for name in ['native_continuous.cpp','native_continuous.hpp','hermite_reference_test.cpp']:files[str(extra/name)]=sha(root/extra/name)
    save(r/'reference_implementation_freeze.json',{'sha256':files,'binary_sha256':sha(binary),'raw_input_sha256':sha(r/'reference_inputs.jsonl.xz'),'only_nominal_reference_changed':True})
    raw=a.raw_output.resolve();raw.parent.mkdir(parents=True,exist_ok=True);start=time.monotonic();child=subprocess.run([str(binary)],input=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    with lzma.open(raw,'xb',preset=1)as out:out.write(child.stdout)
    with raw.open('rb')as out:os.fsync(out.fileno())
    (r/'native_raw.jsonl.xz').symlink_to(os.path.relpath(raw,r));(r/'native_stderr.txt').write_bytes(child.stderr)
    save(r/'native_wrapper.json',{'exit_code':child.returncode,'frames':child.stdout.count(b'\n'),'raw_sha256':sha(raw),'raw_physical':str(raw),'wrapper_s':time.monotonic()-start,'not_full_source_or_actual_controller':True});assert child.returncode==0 and child.stdout.count(b'\n')==20
if __name__=='__main__':main()
