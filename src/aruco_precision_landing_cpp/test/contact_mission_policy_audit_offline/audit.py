"""Read immutable actual episodes, then audit the original reference kernel only."""
import argparse,csv,hashlib,json,os,tarfile
from pathlib import Path
import yaml


FIELDS=['minimum_test_height_m','fast_height_threshold_m','slow_height_threshold_m','fast_rate_mps','medium_rate_mps','slow_rate_mps','recovery_height_m','recovery_rate_mps','max_reference_tracking_error_m']
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):return json.loads(p.read_text())
def save(p,v):
    with p.open('x')as f:json.dump(v,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();root=run.parents[1];protocol=load(run/'protocol_before_implementation.json')
    for name,value in protocol['sha256'].items():assert sha(root/name)==value
    inputs=run/'inputs';inputs.mkdir();parent=root/'build/contact_observed_coarse_recovery_20261016';receipts=[];episodes=[];cases=[]
    config=next(iter(yaml.safe_load((root/'src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml').read_text()).values()))['ros__parameters']
    for scene in range(5):
        manifest=load(parent/f'scene{scene}_final_manifest.json');assert load(parent/f'scene{scene}_final_full_restore_receipt.json')['all_files_actually_written_fsynced_reread'];paths={}
        for entry in manifest['rows']:
            if not any(token in entry['name']for token in ['_coarse.jsonl','_events.jsonl','_metrics.json']):continue
            archive=Path(entry['archive']);assert sha(archive)==entry['archive_sha256']
            with tarfile.open(archive,'r:xz')as tar:data=tar.extractfile(entry['member']).read()
            assert len(data)==entry['bytes']and hashlib.sha256(data).hexdigest()==entry['sha256'];dest=inputs/entry['name']
            with dest.open('xb')as f:f.write(data);f.flush();os.fsync(f.fileno())
            assert sha(dest)==entry['sha256'];receipts.append(dict(entry,extracted_path=str(dest)));paths[entry['name']]=dest
        coarse=[json.loads(line)for line in paths[f'scene_{scene}_coarse.jsonl'].read_text().splitlines()];events=[json.loads(line)for line in paths[f'scene_{scene}_events.jsonl'].read_text().splitlines()];metrics=load(paths[f'scene_{scene}_metrics.json'])
        assert len(coarse)==len(events)==600 and metrics['periods']==600 and metrics['end_time']==1030 and metrics['terminal_commands']==0
        phases=[];previous=None;last_entries=last_reentries=0;references=[]
        for c,e in zip(coarse,events):
            assert c['tick']==e['tick']and c['now']==e['now']and e['advance'];tick=e['tick'];assert tick==len(references)
            assert c['entries']>=last_entries and c['reentries']>=last_reentries
            if previous!=c['mode']:
                phases.append(dict(tick=tick,time=e['now'],mode=c['mode'],kind=e['kind'],height_reference=e['height_reference'],entries=c['entries'],reentries=c['reentries']));previous=c['mode']
            first=e['kind']=='QUALIFIED_APPROACH'and not any(r['kind']=='QUALIFIED_APPROACH'for r in references)
            if first or(c['released_visual']and e['kind']=='QUALIFIED_APPROACH'):
                identity=f'scene{scene}_tick{tick}';cases.append([identity,e['now'],e['height_reference']]+[config['descent.'+key]for key in FIELDS]+[.05])
            if c['released_visual']:assert c['reentries']==last_reentries+1
            references.append({'kind':e['kind'],'reference':e['height_reference']});last_entries=c['entries'];last_reentries=c['reentries']
        assert last_entries==metrics['coarse_entries']and last_reentries==metrics['visual_reentries']
        expected=load(parent/f'scene{scene}_final_positive_acceptance.json')['metrics'];assert metrics==expected
        episodes.append(dict(scene=scene,phases=phases,initial=metrics['initial'],physical33=metrics['physical33'],actual_min_visual_reference=min(r['reference']for r in references if r['kind']=='QUALIFIED_APPROACH'),end_reference=metrics['height_reference'],end_state=metrics['final'],actual_stop=metrics['stop'],terminal_commands=0))
    with(run/'cases.csv').open('x',newline='')as f:
        writer=csv.writer(f);writer.writerow(['case','start_time','initial_reference']+FIELDS+['dt']);writer.writerows(cases);f.flush();os.fsync(f.fileno())
    save(run/'extracted_inputs_manifest.json',{'members':receipts,'all_actually_written_fsynced_reread':True})
    save(run/'actual_policy_audit.json',{'episodes':episodes,'cases':len(cases),'actual_first_touch':False,'new_controller_plant_run':False,'not_a_physical_impossibility_proof':True,'H_s':0})
    print(json.dumps({'episodes':5,'actual_periods':3000,'reference_cases':len(cases),'extracted_members':len(receipts)}),flush=True)


if __name__=='__main__':main()
