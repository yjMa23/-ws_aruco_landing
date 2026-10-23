"""Independent compact-source field audit and exact-clock/coasting/frame checks."""
import argparse,hashlib,json,lzma,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from native_gap_math_reference import f,bounds,norm,quaternion,transpose,vec,chord,iv

def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as out:return json.load(out)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def scalar(curve,clock):
    s=clock-f(curve['reference']);a,b,c,d=map(f,curve['coefficients']);w=f(curve['frequency']);value=f(curve['offset'])+a+b*s;rate=b;acc=f(0)
    if curve['harmonic']:value+=c*iv.sin(w*s)+d*(iv.cos(w*s)-f(1));rate+=w*c*iv.cos(w*s)-w*d*iv.sin(w*s);acc=-w*w*(c*iv.sin(w*s)+d*iv.cos(w*s))
    return value,rate,acc

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];parent=root/'build/contact_joint_continuous_20261019';directory=r/'frame_inputs';data=load(directory/'fixtures.json.xz');sources=load(directory/'qualified_source_subset.json.xz')['sources'];assert len(sources)==20 and len(data['records'])==8060;assert sha(directory/'qualified_source_subset.json.xz')==data['source_subset_sha256'];max_projection=F(0)
    for source in sources:
        name=source['case'];result=load(parent/'cases'/(name+'.json.xz'));snapshot=load(parent/'inputs'/(name+'.json.xz'));assert sha(parent/'cases'/(name+'.json.xz'))==source['parent_payload_sha256'];assert sha(parent/'inputs'/(name+'.json.xz'))==source['snapshot_sha256'];assert source['job']==snapshot['job']and source['origin']==snapshot['origin']and source['curves']==result['curves'];assert source['forecast']==[{'tau':x['tau'],'cell':x['cell'],'mean':x['native_mean_value_d1_d2']}for x in result['forecast']]
        assert source['cells']==[{'start':x['start'],'end':x['end'],'bounds':x['bounds'],'error0':[a[0]for a in x['axis_error']]}for x in result['cells']]
    for row in data['records']:
        source=sources[row['case_index']];cell=source['cells'][row['cell']];v=row['values'];tau=F(row['tau']);clock=f(source['origin'])+f(tau);assert len(v)==66 and np.isfinite(v).all()and row['constructed_not_executed'];assert row['inside_original_task']==(F(source['origin'])+tau<=1030);native=[scalar(c,clock)for c in source['curves']]
        for axis in range(6):
            center=native[axis][0]
            if axis<3:center+=f(source['job']['first_body'][axis])+f(source['job']['first_velocity'][axis])*(clock-f(source['job']['first_time']));stored=v[18+axis]
            else:stored=v[51+axis-3]
            lo,hi=map(F,cell['error0'][axis]);shift=center-f(stored);lower=lo+bounds(shift)[0];upper=hi+bounds(shift)[1];assert F(v[54+2*axis])<=lower and F(v[55+2*axis])>=upper
        assert v[35:38]==cell['bounds'][:3]and v[38]>=cell['bounds'][3]
        # Reconstruct the mean NED omega from chart derivatives with independent matrix axes.
        from native_gap_math_reference import rotations,mat
        rz,rx,ry=rotations([f(x)for x in v[51:54]]);az=[f(0),f(0),f(1)];ax=vec(rz,[f(1),f(0),f(0)]);ay=vec(mat(rz,rx),[f(0),f(1),f(0)]);rate=[native[j][1]for j in [3,4,5]];omega=[rate[0]*az[k]+rate[1]*ax[k]+rate[2]*ay[k]for k in range(3)];omega=[omega[0],-omega[1],-omega[2]];deck=vec(transpose(quaternion(v[24:28])),omega);projection=norm([deck[k]-f(v[28+k])for k in range(3)]);max_projection=max(max_projection,bounds(projection)[1]);assert bounds(projection)[1]<F(2e-10)
        required=f(cell['bounds'][3])+chord(f(cell['bounds'][2]))*norm(omega);assert F(v[38])>=bounds(required)[1]
        if row['variant']=='constructed_clock1ms':assert v[50]==.001
        else:assert v[50]==0.
    result={'pass_':True,'all20_source_fields_matched_qualified_parent':True,'all8060_exact_clock_native_world_error_inclusions':True,'all8060_original_guard_rate_frame_contracts':True,'maximum_projection_and_nominal_rate_roundoff_radps':float(max_projection),'all_constructed_not_executed':True,'no_GT_profile_fields_consumed':True,'sha256':{p.name:sha(p)for p in directory.iterdir()if p.is_file()}}
    with(r/'verified_input_receipt.json').open('x')as f_out:json.dump(result,f_out,indent=2);f_out.write('\n');f_out.flush();os.fsync(f_out.fileno())
    print(json.dumps(result),flush=True)
if __name__=='__main__':main()
