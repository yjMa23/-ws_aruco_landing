"""Independent canonical development sensor/split/MT stream and original-grid audit."""
import argparse,csv,hashlib,importlib.util,json,math
from collections import Counter
from pathlib import Path
import numpy as np

class MT19937:
    def __init__(self,seed):
        self.state=[seed&0xffffffff]
        for i in range(1,624):
            x=self.state[-1];self.state.append((1812433253*(x^(x>>30))+i)&0xffffffff)
        self.index=624
    def raw(self):
        if self.index==624:
            for i in range(624):
                y=(self.state[i]&0x80000000)|(self.state[(i+1)%624]&0x7fffffff)
                self.state[i]=self.state[(i+397)%624]^(y>>1)^(0x9908b0df if y&1 else 0)
            self.index=0
        y=self.state[self.index];self.index+=1
        y^=y>>11;y^=(y<<7)&0x9d2c5680;y^=(y<<15)&0xefc60000;y^=y>>18
        return y&0xffffffff

def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,required=True);parser.add_argument('--original-joint',type=Path,required=True)
    parser.add_argument('--legacy',type=Path,required=True);parser.add_argument('--original-legacy',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();assert not args.output.exists()
    tests=Path(__file__).resolve().parents[1];ref=load('dev_sensor_reference',tests/'synthetic_prediction_offline/test_synthetic_prediction_reference.py')
    joint=load('dev_original_grid_reference',tests/'synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py')
    known=[3499211612,581869302,3890346734,3586334585,545404204,4161255391,3922919429,949333985,2715962298,1323567403]
    mt=MT19937(5489);assert [mt.raw() for _ in known]==known
    config=json.loads((args.source/'config.json').read_text());old=json.loads((args.original_joint/'config.json').read_text())
    for key in ('duration_s','dt_s','dropout_pattern_period_s','position_noise_std_m','rotation_vector_noise_std_rad','profile_contract','prediction_frame','odometry_assumption','dropout_phase_distribution','real_H_s','runtime_qualified'):assert config[key]==old[key]
    assert config['split']=='development' and config['episodes_per_scene']==1
    assert config['controller_test_generated'] is False and config['calibration_artifact_refitted'] is False
    profiles=list(csv.DictReader((args.source/'episodes.csv').open()));assert len(profiles)==5
    scenes=['static','constant','heave','rollpitch','combined'];by_episode={p['episode']:p for p in profiles}
    old_profiles=list(csv.DictReader((args.original_joint/'episodes.csv').open()))+list(csv.DictReader((args.original_legacy/'episodes.csv').open()))
    old_seeds={int(p['seed']) for p in old_profiles};old_ids={p['episode'] for p in old_profiles}
    new_seeds={int(p['seed']) for p in profiles};assert not new_seeds&old_seeds and not set(by_episode)&old_ids
    for j,p in enumerate(profiles):
        assert p['scene']==scenes[j] and p['split']=='development' and int(p['seed'])==1100000001+100000*j
        assert p['episode']==f"controller_development_{scenes[j]}_{p['seed']}"
        old_profile=next(q for q in old_profiles if q['episode']==f'prospective_test_{scenes[j]}_{310000001+100000*j}')
        for key in p:
            if key not in ('episode','split','scene','seed','dropout_phase'):assert float(p[key])==float(old_profile[key]),key
    raw_by_episode={};observations=list(csv.DictReader((args.source/'observations.csv').open()));assert len(observations)==3005
    maximum=0.;missing=Counter();digest_per_episode={};draws=0
    for p in profiles:
        mt=MT19937(int(p['seed']));phase=mt.raw()%31;assert phase==int(p['dropout_phase']);draws+=1
        rows=[r for r in observations if r['episode']==p['episode']];assert len(rows)==601
        for tick,r in enumerate(rows):
            t=.05*tick;assert r['split']==p['split'] and r['scene']==p['scene'] and r['seed']==p['seed']
            assert int(r['tick'])==tick and float(r['time_s'])==1000.+t
            sigma=[.01,.01,.015,.003,.003,.003];noise=np.array([math.sqrt(3)*s*(2*(mt.raw()+.5)/4294967296.-1) for s in sigma]);draws+=6
            position,velocity,q,omega=ref.truth(p,t);uav=np.array([.2*t,-.1*t,-5.]);body_v=np.array([.2,-.1,0.])
            measured=ref.qm(ref.exp(noise[3:]),q)
            expected=np.r_[position-uav+noise[:3],measured,uav,body_v]
            got=np.array([float(r[k]) for k in ('rel_px','rel_py','rel_pz','qw','qx','qy','qz','uav_px','uav_py','uav_pz','uav_vx','uav_vy','uav_vz')])
            difference=float(np.abs(expected-got).max());maximum=max(maximum,difference);assert difference<=1e-12
            loss=tick%300;available=((tick+phase)%31>=2) and not(120<=loss<=128 or 200<=loss<=246)
            assert int(r['available'])==int(available);missing[p['scene']]+=not available
    gate_path=args.source/'origin_gate.csv';assert not gate_path.exists()
    origin_count=supported_count=invalid_count=residual_count=0;episode_reports=[]
    with gate_path.open('x',newline='') as f:
        fields=['episode','split','scene','seed','tick','origin_time_s','valid','update_status','accepted_since_initialization','supported_origin'];writer=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');writer.writeheader()
        for episode,numbers in joint.prediction_groups(args.source/'predictions.csv'):
            p=by_episode[episode];value=joint.evaluate_episode(p,numbers,601)
            rows=value['origin'];support=value['supported'];counts=value['counts']
            for i,row in enumerate(rows):
                writer.writerow(dict(zip(fields,[episode,p['split'],p['scene'],p['seed'],i,format(row[2],'.17g'),int(row[3]),int(row[4]),counts[i],int(support[i])])))
            origin_count+=len(rows);supported_count+=int(support.sum());invalid_count+=int((rows[:,3]==0).sum());residual_count+=len(value['errors'])
            episode_reports.append({'episode':episode,'scene':p['scene'],'supported_origins':int(support.sum()),'invalid_origins':int((rows[:,3]==0).sum()),'maximum_residual_by_tau_channel':value['maxima'].tolist(),'scope':'development residuals only, not calibration or independent controller test'})
    assert origin_count==3005 and residual_count>0
    legacy={}
    for name in ['config.json','episodes.csv','observations.csv']:
        digest=sha(args.legacy/name);assert digest==sha(args.original_legacy/name);legacy[name]=digest
    artifact=args.original_joint/'calibration_artifact.json';qualification=args.original_joint/'qualification.json'
    assert sha(artifact)=='1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868'
    assert sha(qualification)=='d7b2edd197cc5a4ed1015583522cbd1ea31ff57af4a0e53032d34fe0142308ad'
    result={'pass':True,'new_development_episodes':5,'observations':3005,'origins':origin_count,'supported_origins':supported_count,'invalid_origins_retained':invalid_count,'valid_prediction_residual_rows':residual_count,'independent_mt_uint32_draws':draws,'maximum_sensor_difference':maximum,'dropout_by_scene':dict(missing),'new_seeds':sorted(new_seeds),'disjoint_old_episodes':len(old_profiles),'legacy_three_files_byte_identical':legacy,'source_sha256':{p.name:sha(p) for p in args.source.iterdir() if p.is_file()},'original_artifact_sha256':sha(artifact),'original_qualification_sha256':sha(qualification),'original_joint_config_sha256':sha(args.original_joint/'config.json'),'episodes':episode_reports,'controller_test_generated':False,'calibration_refitted':False,'runtime':False,'real_H_s':0,'controller_or_guard_consumed':False}
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('episodes','source_sha256')}))

if __name__=='__main__':main()
