"""Qualified native-source fields only; constructed geometry cases, not executed UAV states."""
import argparse,hashlib,json,lzma,os,sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_joint_continuous_offline'))
from joint_continuous import nominal_interval,I,sincos
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_local_coefficient_offline'))
from local_enclosure import rotation_motion

def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):
    with(lzma.open(p,'xt',preset=1)if p.suffix=='.xz'else p.open('x'))as f:json.dump(v,f,separators=(',',':'),allow_nan=False);f.write('\n')
    with p.open('rb')as f:os.fsync(f.fileno())
def down(x):return float(np.nextafter(float(x),-np.inf))
def up(x):return float(np.nextafter(float(x),np.inf))
def shifted_error(pair,nominal,stored):
    lo,hi=map(F,pair);shift=nominal-I(stored)
    return [down(lo+F(float(shift.lo))),up(hi+F(float(shift.hi)))]

def deck_rate_radius(bounds,omega):
    radius=I(bounds[3]);angle=I(min(np.pi,bounds[2]));speed=sum((I(float(v)).square()for v in omega),I()).root()
    return float((radius+I(2.)*sincos(angle/I(2.))[0]*speed+I(2e-10)).hi)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);r=parser.parse_args().run.resolve();root=r.parents[1];parent=root/'build/contact_joint_continuous_20261019'
    for name,h in load(r/'protocol_before_code.json')['sha256'].items():assert sha(root/name)==h,name
    assert load(parent/'restored_proofs.json')['pass_'];storage=r/'frame_inputs';storage.mkdir(exist_ok=True);cases=[];records=[];sources=[]
    for case_index,entry in enumerate(load(parent/'development_index.json')['cases']):
        name=entry['case'];snapshot=load(parent/'inputs'/(name+'.json.xz'));path=parent/'cases'/(name+'.json.xz');result=load(path);assert result['complete'];source={'case':name,'origin':snapshot['origin'],'job':snapshot['job'],'curves':result['curves'],'cells':[{'start':c['start'],'end':c['end'],'bounds':c['bounds'],'error0':[a[0]for a in c['axis_error']]}for c in result['cells']],'forecast':[{'tau':p['tau'],'cell':p['cell'],'mean':p['native_mean_value_d1_d2']}for p in result['forecast']],'parent_payload_sha256':sha(path),'snapshot_sha256':sha(parent/'inputs'/(name+'.json.xz'))};sources.append(source);values=[(F(p['tau']),'node',p['cell'],np.array(p['mean']))for p in source['forecast']]+[((F(c['start'])+F(c['end']))/2,'interior',k,None)for k,c in enumerate(source['cells'])]
        for point_index,(tau,location,cell_index,mean)in enumerate(values):
            cell=source['cells'][cell_index];tau_interval=I(down(tau),up(tau));intervals=[nominal_interval(curve,source['origin'],tau_interval)for curve in source['curves']]
            if mean is None:mean=np.array([[float(v.midpoint())for v in axis]for axis in intervals])
            native=[]
            for axis in range(6):
                native.append(shifted_error(cell['error0'][axis],intervals[axis][0],mean[axis,0]))
            rd,omega,alpha=rotation_motion(mean);body_bounds=list(cell['bounds'][:3])+[deck_rate_radius(cell['bounds'],omega)];rb=rd@np.diag([1.,-1.,-1.]);clock=F(source['origin'])+tau;g=np.array(source['job']['first_body'])+np.array(source['job']['first_velocity'])*float(clock-F(source['job']['first_time']));deck_p=mean[:3,0]+g;deck_v=mean[:3,1]+np.array(source['job']['first_velocity']);arm=np.array([-.02,.01,.197]);state_p=deck_p+rd[:,2]*.005-rb@arm;state_v=deck_v+np.cross(omega,state_p-deck_p)-.01*rd[:,2];rate=rb.T@omega;thrust=1.5*9.81
            # coasting→NED也包含参考漂移和最后加法的舍入，不能只平移mean丢掉误差。
            delta_clock=I(source['origin'])+tau_interval-I(source['job']['first_time'])
            for axis in range(3):
                reference=I(source['job']['first_body'][axis])+I(source['job']['first_velocity'][axis])*delta_clock
                native[axis]=shifted_error(cell['error0'][axis],intervals[axis][0]+reference,deck_p[axis])
            def record(elevated,time_error=0.):
                p=state_p+rd[:,2]*5. if elevated else state_p
                raw=[*p,*state_v,*np.roll(Rotation.from_matrix(rb).as_quat(),1),thrust,*rate,thrust,*rate,*deck_p,*deck_v,*np.roll(Rotation.from_matrix(rd).as_quat(),1),*(rd.T@omega),.0001,.0001,.0001,.0001,*body_bounds,5.,20.,3.,4.,2.,5.,3.,1.,.001,.001,.0001,time_error,*mean[3:,0],*np.array(native).flat];assert len(raw)==66 and np.isfinite(raw).all()
                return {'id':len(records),'case_index':case_index,'point_index':point_index,'cell':cell_index,'tau':str(tau),'location':location,'variant':'constructed_elevated5m'if elevated else('constructed_clock1ms'if time_error else'constructed_aligned'),'constructed_not_executed':True,'inside_original_task':clock<=1030,'values':list(map(float,raw))}
            records.append(record(False))
            if location=='node'and tau==F(.05):
                records.append(record(True));records.append(record(False,.001))
        cases.append({'case':name,'records':sum(x['case_index']==case_index for x in records)})
    assert len(sources)==20 and len(records)==8060;save(storage/'qualified_source_subset.json.xz',{'sources':sources,'no_GT_read':True});save(storage/'fixtures.json.xz',{'records':records,'cases':cases,'source_subset_sha256':sha(storage/'qualified_source_subset.json.xz'),'all_constructed_geometry_only':True})
    with lzma.open(storage/'fixtures.txt.xz','xt',preset=1)as f:
        f.write(str(len(records))+'\n')
        for row in records:f.write(str(row['id'])+' '+' '.join(format(v,'.17g')for v in row['values'])+'\n')
    with(storage/'fixtures.txt.xz').open('rb')as f:os.fsync(f.fileno())
    print(json.dumps({'records':len(records),'qualified_sources':20,'constructed_point_geometry_only':True}),flush=True)
if __name__=='__main__':main()
