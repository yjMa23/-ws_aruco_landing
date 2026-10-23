"""Rebuild frozen forest in a restored root, replay all20, recheck every proof."""
import argparse,hashlib,json,lzma,os,shutil,subprocess,sys
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):return json.loads(p.read_text())
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def stripped(x):
    if isinstance(x,dict):return {k:stripped(v)for k,v in x.items()if not k.endswith('_s')}
    if isinstance(x,list):return list(map(stripped,x))
    return x

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path);p.add_argument('--reference-run',required=True,type=Path);p.add_argument('--run',required=True,type=Path);args=p.parse_args();root=args.root.resolve();parent=args.reference_run.resolve();r=args.run.resolve();r.mkdir();(r/'tmp').mkdir();prefix=root/'vendor/acados';s=Path('src/aruco_precision_landing_cpp/test/contact_native_forest_offline')
    freeze=load(parent/'implementation_freeze.json')
    for name,h in freeze['sha256'].items():assert sha(root/name)==h,name
    shutil.copytree(parent/'inputs',r/'inputs');shutil.copyfile(parent/'run.py',r/'run.py');shutil.copyfile(parent/'protocol_before_code.json',r/'protocol_before_code.json')
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',TMPDIR=str(r/'tmp'),LD_LIBRARY_PATH=str(prefix/'lib'))
    def run(label,args):
        rc=subprocess.call([sys.executable,str(r/'run.py'),label]+list(map(str,args)),cwd=root,env=env)
        if rc:raise RuntimeError((label,rc))
    run('configure_actual',['cmake','-S',s,'-B',r/'native','-DHPIPM_PREFIX='+str(prefix),'-DCMAKE_BUILD_TYPE=Release'])
    run('build_actual',['cmake','--build',r/'native','-j2']);run('unit_actual',['ctest','--test-dir',r/'native','--output-on-failure'])
    run('reader_units_actual',[sys.executable,'-m','unittest','discover','-s',s,'-p','test_*.py'])
    freeze['binary_sha256']=sha(r/'native/export_forest');freeze['cold_rebuilt_frozen_source']=True;save(r/'implementation_freeze.json',freeze)
    run('full20_actual',[sys.executable,s/'run_development.py','--run',r])
    files=[x for x in(r/'inputs').iterdir()if x.is_file()]+[x for x in(r/'cases').iterdir()if x.is_file()]+[r/'development_index.json']
    save(r/'output_freeze.json',{'sha256':{str(p.relative_to(r)):sha(p)for p in files}})
    run('independent_full_actual',[sys.executable,s/'verify_forest_recurrence.py','--run',r,'--output',r/'independent_report.json'])
    assert load(r/'independent_report.json')==load(parent/'independent_report.json');rows=0
    for entry in load(parent/'development_index.json')['cases']:
        name=entry['case']+'.jsonl.xz'
        with lzma.open(parent/'cases'/name,'rt')as a,lzma.open(r/'cases'/name,'rt')as b:
            for first in a:
                second=b.readline();assert second and stripped(json.loads(first))==stripped(json.loads(second)),(name,rows);rows+=1
            assert not b.readline()
    save(r/'restored_proofs.json',{'pass_':True,'cases':20,'all_non_time_raw_records_identical':rows,'full_math_report_identical':True,'frozen_inputs_and_source_identical':True,'original_binary_sha256':sha(parent/'native/export_forest'),'rebuilt_binary_sha256':sha(r/'native/export_forest'),'H_s':0})
    print('FOREST_COLD_FULL20_AND_COMPLETE_MATH_PASS',rows,flush=True)
if __name__=='__main__':main()
