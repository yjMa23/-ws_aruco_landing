"""Copy original aligned development frames and verify all20 causal prefixes."""
import argparse,json,hashlib,os,shutil
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];old=root/'build/contact_incremental_halfspace_20261019';parent=root/'build/contact_native_forest_equilibrated_20261019';assert json.loads((old/'independent_report.json').read_text())['pass_'];assert json.loads((parent/'independent_report.json').read_text())['pass_math']
    frames=json.loads((old/'inputs/frames.json').read_text());assert len(frames)==3005;inputs=r/'inputs';inputs.mkdir();(inputs/'prefixes').mkdir();shutil.copyfile(old/'inputs/frames.json',inputs/'frames.json')
    parents=json.loads((parent/'inputs/index.json').read_text())['cases'];by_key={}
    for entry in parents:
        episode,tick=entry['case'].rsplit('_',1);by_key[(episode,int(tick))]=entry
    episodes=list(dict.fromkeys(x['case'].rsplit('_',1)[0]for x in parents));assert len(episodes)==5;current=-1;history=[];verified=[]
    for frame in frames:
        if frame['episode']!=current:current=frame['episode'];history=[{'times':[],'values':[],'errors':[]}for _ in range(6)]
        if frame['recapture']:history[3]={'times':[],'values':[],'errors':[]}
        if frame['available']:
            for j,h in enumerate(history):h['times'].append(frame['time']);h['values'].append(frame['values'][j]);h['errors'].append(frame['errors'][j])
        if frame['tick']in [100,300,400,600]:
            entry=by_key[(episodes[current],frame['tick'])];source=parent/'inputs'/entry['file'];assert sha(source)==entry['sha256'];original=json.loads(source.read_text());assert original['origin']==frame['time']and original['axes']==history,entry['case'];target=inputs/'prefixes'/entry['file'];shutil.copyfile(source,target);verified.append({**entry,'episode':current,'tick':frame['tick'],'origin':frame['time']})
    assert len(verified)==20;save(inputs/'prefixes.json',{'cases':verified,'episode_names':episodes});names=[str(p.relative_to(r))for p in inputs.rglob('*')if p.is_file()];save(r/'verified_input_receipt.json',{'pass_':True,'frames':3005,'all20_original_causal_axis_histories_exact':True,'parent_frames_sha256':sha(old/'inputs/frames.json'),'parent_full_forest_math_sha256':sha(parent/'independent_report.json'),'sha256':{name:sha(r/name)for name in names},'GT_read':False});print('ORIGINAL3005_AND20_PREFIXES_VERIFIED',flush=True)
if __name__=='__main__':main()
