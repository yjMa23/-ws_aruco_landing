"""Authenticate the distinct development domain and export original continuous math; no control."""
import argparse,csv,hashlib,json,subprocess,time
from pathlib import Path

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n')
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--source',type=Path,required=True);parser.add_argument('--verified-development',type=Path,required=True);parser.add_argument('--original-joint',type=Path,required=True);parser.add_argument('--binary',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    before=time.monotonic();verification=json.loads(args.verified_development.read_text());assert verification['pass'] and verification['new_development_episodes']==5 and not verification['controller_test_generated'] and not verification['controller_or_guard_consumed']
    source_files=['config.json','episodes.csv','observations.csv','predictions.csv','origin_gate.csv'];identities={name:sha(args.source/name) for name in source_files}
    assert all(digest==verification['source_sha256'][name] for name,digest in identities.items())
    old=args.original_joint;artifact=json.loads((old/'calibration_artifact.json').read_text());qualification=json.loads((old/'qualification.json').read_text());config=json.loads((args.source/'config.json').read_text());oldconfig=json.loads((old/'config.json').read_text())
    assert sha(old/'calibration_artifact.json')==verification['original_artifact_sha256']=='1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868'
    assert sha(old/'qualification.json')==verification['original_qualification_sha256']=='d7b2edd197cc5a4ed1015583522cbd1ea31ff57af4a0e53032d34fe0142308ad'
    assert artifact['source_config_sha256']==sha(old/'config.json')==verification['original_joint_config_sha256']
    for k in ['duration_s','dt_s','dropout_pattern_period_s','position_noise_std_m','rotation_vector_noise_std_rad','profile_contract','prediction_frame','odometry_assumption','dropout_phase_distribution']:assert config[k]==oldconfig[k]
    for v in [artifact,qualification]:assert v['real_H_s']==0 and v['runtime_qualified'] is False
    assert artifact['continuous_time_qualified'] is False and artifact['execution_residual_qualified'] is False
    selected=list(csv.DictReader((args.source/'episodes.csv').open()));assert len(selected)==5 and all(p['split']=='development' for p in selected)
    args.output.mkdir(parents=True,exist_ok=False)
    for name in ['observations.csv','origin_gate.csv']:(args.output/name).write_bytes((args.source/name).read_bytes())
    with (args.output/'selected.csv').open('x',newline='') as f:
        out=csv.writer(f,lineterminator='\n');out.writerow(['episode','epoch']);out.writerows((p['episode'],j+1) for j,p in enumerate(selected))
    channels=['position_m','velocity_mps','orientation_rad','angular_velocity_radps']
    with (args.output/'bounds.csv').open('x',newline='') as f:
        out=csv.writer(f,lineterminator='\n');out.writerow(['tau_s']+channels);out.writerows([r['tau_s']]+[r[k] for k in channels] for r in artifact['global_bounds'])
    metadata={'schema':'controller_development_continuous_prediction_export_v1','selected':[dict(p,epoch=j+1) for j,p in enumerate(selected)],'selected_rule':'preregistered separate development five seeds; no new controller test','source_sha256':identities,'development_verification_sha256':sha(args.verified_development),'original_artifact_sha256':sha(old/'calibration_artifact.json'),'original_qualification_sha256':sha(old/'qualification.json'),'original_domain_config_sha256':sha(old/'config.json'),'binary_sha256':sha(args.binary),'whole_motion':{'speed_mps':2.,'acceleration_mps2':5.,'angular_speed_radps':3.,'angular_acceleration_radps2':1.},'real_H_s':0,'runtime_qualified':False,'execution_residual_qualified':False,'new_independent_statistical_qualification':False,'calibration_refitted':False,'consumer':'UNCONSUMED'}
    save(args.output/'metadata.json',metadata)
    command=[str(args.binary),'--predictions',str(args.source/'predictions.csv'),'--gate',str(args.source/'origin_gate.csv'),'--bounds',str(args.output/'bounds.csv'),'--selected',str(args.output/'selected.csv'),'--output',str(args.output)]
    result=subprocess.run(command,capture_output=True,text=True);save(args.output/'command.json',{'command':command,'exit_code':result.returncode,'stdout':result.stdout,'stderr':result.stderr})
    if result.returncode:raise RuntimeError(result.stderr)
    summary=json.loads((args.output/'source_validation.json').read_text());assert summary['origins']==summary['selected_origins']==3005 and summary['supported_origins']==summary['accepted']==1997 and summary['dense_rows']==1997*201 and summary['endpoint_rows']==60100
    save(args.output/'export_result.json',{'pass':True,'summary':summary,'input_sha256':identities,'original_artifact_sha256':metadata['original_artifact_sha256'],'original_qualification_sha256':metadata['original_qualification_sha256'],'output_sha256':{p.name:sha(p) for p in args.output.iterdir() if p.is_file()},'elapsed_s':time.monotonic()-before,'new_independent_statistical_qualification':False,'real_H_s':0,'runtime':False,'execution':False,'consumer':'UNCONSUMED'})
    print(json.dumps(summary))
if __name__=='__main__':main()
