"""Frozen development20 ->120 single-axis references; no GT or controller input."""
import argparse,json,lzma,os,subprocess,sys,time
from pathlib import Path
from continuous_io import load,save,sha
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--parent',type=Path,required=True);p.add_argument('--raw-output',type=Path);a=p.parse_args();r=a.run.resolve();parent=a.parent.resolve();root=r.parents[1]
    assert load(parent/'independent_report.json')['pass_math']and load(parent/'protocol_before_stream.json')['same_original3005_development_only']
    snapshots=sorted((parent/'snapshots').glob('*.json.xz'));assert len(snapshots)==20;cases=[];source_hashes={}
    for source in snapshots:
        frame=load(source);assert frame['ready'];source_hashes[str(source)]=sha(source)
        for axis,v in enumerate(frame['axes']):
            values=[[lo/2. + hi/2. for lo,hi in zip(l,h)]for l,h in zip(v['lower'],v['upper'])]
            cases.append({'id':len(cases),'episode':frame['episode'],'tick':frame['tick'],'axis':axis,'curve':{'kind':'support_midpoint_hermite','reference':frame['origin'],'anchors':[.05,.25,1.],'centers':values}})
    binary=r/'native/export_hermite_reference';module=Path(__file__).resolve().parent;files=[*module.glob('*.cpp'),*module.glob('*.hpp'),module/'CMakeLists.txt',Path(__file__),module.parent/'contact_joint_strip_offline/interval.hpp',module.parent/'contact_persistent_forest_offline/independent_reference.py']
    save(r/'reference_input_cases.json',cases);text=''.join(' '.join([str(c['id'])]+[format(v,'.17g')for row in c['curve']['centers']for v in row])+'\n'for c in cases);(r/'reference_input.txt').write_text(text)
    save(r/'reference_protocol_before_execution.json',{'sha256':{str(f.relative_to(root)):sha(f)for f in files},'binary_sha256':sha(binary),'cases_sha256':sha(r/'reference_input_cases.json'),'text_sha256':sha(r/'reference_input.txt'),'parent_snapshots_sha256':source_hashes,'development_only':True,'GT_read':False,'H_s':0})
    raw=a.raw_output.resolve()if a.raw_output else r/'reference_raw.jsonl.xz';raw.parent.mkdir(parents=True,exist_ok=True);begin=time.monotonic();child=subprocess.run([str(binary)],input=text.encode(),stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    with lzma.open(raw,'xb',preset=1)as out:out.write(child.stdout)
    with raw.open('rb')as out:os.fsync(out.fileno())
    if raw!=r/'reference_raw.jsonl.xz':(r/'reference_raw.jsonl.xz').symlink_to(os.path.relpath(raw,r))
    (r/'reference_stderr.txt').write_bytes(child.stderr);save(r/'reference_native_wrapper.json',{'exit_code':child.returncode,'records':child.stdout.count(b'\n'),'raw_sha256':sha(raw),'raw_physical':str(raw),'wrapper_whole_s':time.monotonic()-begin,'no_full_source_or_control_timing':True});assert child.returncode==0 and child.stdout.count(b'\n')==240
    print('REFERENCE120_NATIVE_PASS',flush=True)
if __name__=='__main__':main()
