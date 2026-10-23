"""Independent Fraction Hermite systems and 80-digit interval gap/mean verification."""
import argparse,hashlib,importlib.util,json,lzma,math,os,sys
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
old=Path(__file__).resolve().parents[1]/'contact_bounded_harmonic_offline';sys.path.insert(0,str(old));loader=importlib.util.spec_from_file_location('old_independent_hermite',old/'verify_continuous_envelope.py');hermite=importlib.util.module_from_spec(loader);loader.loader.exec_module(hermite)
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_persistent_forest_offline'))
import independent_reference as reference_math
import independent_current_state as current_math
mp.mp.dps=80;mp.iv.dps=80;PAD=F(2e-10);TAUS=[F(.05),F(.25),F(1.)]
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,value):
    with p.open('x')as f:json.dump(value,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def mf(x):
    x=F(x);return mp.mpf(x.numerator)/x.denominator
def iv(x):
    x=F(x);return mp.iv.mpf(x.numerator)/mp.iv.mpf(x.denominator)
def bounds(x):
    def exact(v):
        sign,mantissa,exponent,_=v;return F(-mantissa if sign else mantissa)*F(2)**exponent
    return exact(x._mpi_[0]),exact(x._mpi_[1])
def interval(a,b):return mp.iv.mpf([mp.make_mpf(iv(a)._mpi_[0]),mp.make_mpf(iv(b)._mpi_[1])])
def magnitude(x):return max(map(abs,bounds(x)))
def nominal(curve,origin,tau):
    if curve.get('kind')==current_math.KIND:
        period=bounds(tau);return [interval(*current_math.reference(curve,origin,d,period))for d in range(3)]
    if 'kind'in curve:
        assert curve['kind']==reference_math.KIND and F(curve['reference'])==F(origin)
        left,right=bounds(tau);return [interval(*reference_math.interval(curve,d,left,right))for d in range(3)]
    s=iv(origin)+tau-iv(curve['reference']);a,b,c,d=map(iv,curve['coefficients']);w=iv(curve['frequency']);values=[iv(curve['offset'])+a+b*s,b,iv(0)]
    if curve['harmonic']:
        sn,cs=mp.iv.sin(w*s),mp.iv.cos(w*s);values=[values[0]+c*sn+d*(cs-iv(1)),b+w*c*cs-w*d*sn,-w*w*c*sn-w*w*d*cs]
    return values
def scalar(curve,origin,tau):
    if curve.get('kind')==current_math.KIND:
        return [mf(current_math.reference(curve,origin,d,(tau,tau))[0])for d in range(3)]
    if 'kind'in curve:
        assert curve['kind']==reference_math.KIND and F(curve['reference'])==F(origin)
        return [mf(reference_math.scalar(curve,d,F(tau)))for d in range(3)]
    s=mf(F(origin)+F(tau)-F(curve['reference']));a,b,c,d=map(mf,curve['coefficients']);w=mf(curve['frequency']);v=[mf(curve['offset'])+a+b*s,b,mp.mpf(0)]
    if curve['harmonic']:v=[v[0]+c*mp.sin(w*s)+d*(mp.cos(w*s)-1),b+w*c*mp.cos(w*s)-w*d*mp.sin(w*s),-w*w*c*mp.sin(w*s)-w*w*d*mp.cos(w*s)]
    return v
def gap(curves,origin,period,error):
    angles=[nominal(c,origin,interval(*period))[0]+interval(-PAD,PAD)for c in curves[3:]];y,r,p=angles;sy,cy=mp.iv.sin(y),mp.iv.cos(y);sr,cr=mp.iv.sin(r),mp.iv.cos(r);sp,cp=mp.iv.sin(p),mp.iv.cos(p);normal=[cy*sp+sy*sr*cp,-sy*sp+cy*sr*cp,-cr*cp];delta=[interval(*axis[0])+interval(-PAD,PAD)for axis in error];eta=[magnitude(d)for d in delta];angle=sum(eta[3:],F(0));position=mp.iv.sqrt(sum((iv(x)**2 for x in eta[:3]),iv(0)));maximum=F(0)
    for x in [F(-.125),F(.125)]:
        for z in [F(-.132),F(.132)]:
            coefficients=[iv(x)*sr+iv(z)*sp*cr,-iv(z)*cp,iv(x)];linear=-sum((a*b for a,b in zip(normal,delta[:3])),iv(0))+sum((a*b for a,b in zip(coefficients,delta[3:])),iv(0));arm=mp.iv.sqrt(iv(x*x+z*z+F(.005)**2));value=iv(magnitude(linear))+arm*iv(angle*angle/2)+iv(angle)*position+iv(PAD);maximum=max(maximum,bounds(value)[1])
    return maximum
def motion(value):
    y,r,p=[x[0]for x in value[3:]];yd,rd,pd=[x[1]for x in value[3:]];ydd,rdd,pdd=[x[2]for x in value[3:]];sy,cy,sr,cr,sp,cp=mp.sin(y),mp.cos(y),mp.sin(r),mp.cos(r),mp.sin(p),mp.cos(p)
    z=mp.matrix([[cy,-sy,0],[sy,cy,0],[0,0,1]]);dz=mp.matrix([[-sy,-cy,0],[cy,-sy,0],[0,0,0]]);ddz=mp.matrix([[-cy,sy,0],[-sy,-cy,0],[0,0,0]]);x=mp.matrix([[1,0,0],[0,cr,-sr],[0,sr,cr]]);dx=mp.matrix([[0,0,0],[0,-sr,-cr],[0,cr,-sr]]);ddx=mp.matrix([[0,0,0],[0,-cr,sr],[0,-sr,-cr]]);q=mp.matrix([[cp,0,sp],[0,1,0],[-sp,0,cp]]);dq=mp.matrix([[-sp,0,cp],[0,0,0],[-cp,0,-sp]]);ddq=mp.matrix([[-cp,0,-sp],[0,0,0],[sp,0,-cp]]);l=mp.diag([1,-1,-1]);rotation=l*z*x*q;first=l*(dz*yd*x*q+z*dx*rd*q+z*x*dq*pd);second=l*((ddz*yd**2+dz*ydd)*x*q+z*(ddx*rd**2+dx*rdd)*q+z*x*(ddq*pd**2+dq*pdd)+2*dz*yd*dx*rd*q+2*dz*yd*x*dq*pd+2*z*dx*rd*dq*pd);omega=first*rotation.T;alpha=second*rotation.T+first*first.T;vee=lambda m:[m[2,1],m[0,2],m[1,0]];return rotation,vee(omega),vee(alpha)
def verify_payload(snapshot,result):
    assert result['complete']and result['no_new_LP_solves']and result['H_s']==0 and len(result['cells'])==200 and len(result['forecast'])==201;curves=[a['curve']for a in snapshot['axes']];assert result['curves']==curves;anchors=[];caps=[];amplitudes=[]
    assert len(curves)==len(result['nominal_amplitudes'])==len(result['derivative_caps'])==len(result['anchor_error'])==6
    for axis,stored_amp,stored_cap,stored_anchor in zip(snapshot['axes'],result['nominal_amplitudes'],result['derivative_caps'],result['anchor_error']):
        assert np.shape(stored_anchor)==(3,3,2)
        curve=axis['curve'];amp=F(stored_amp);squared=sum((F(x)**2 for x in curve['coefficients'][2:]),F(0));assert (amp==0 and(not curve['harmonic']or squared==0))or(amp>=0 and amp*amp>=squared and F(math.nextafter(float(amp),-math.inf))**2<squared);amplitudes.append(amp);expected={k:F(0)if not curve['harmonic']else max(F(leaf['cap'])*max(map(abs,map(F,leaf['interval'])))**k for leaf in axis['retained'])+amp*abs(F(curve['frequency']))**k for k in [4,5,6]};assert {int(k):F(v)for k,v in stored_cap.items()}==expected;caps.append(expected);anchor=[[[F(v)for v in pair]for pair in derivative]for derivative in stored_anchor]
        for k,tau in enumerate(TAUS):
            mean=nominal(curve,snapshot['origin'],iv(tau))
            for j in range(3):
                lower,upper=bounds(mean[j]);implied_hi=F(axis['lower'][j][k])-anchor[j][k][0]-PAD;implied_lo=F(axis['upper'][j][k])-anchor[j][k][1]+PAD;assert implied_lo<=lower<=upper<=implied_hi and implied_hi-implied_lo<F(1e-8)
        anchors.append(anchor)
    rates=[abs(F(c['coefficients'][1]))+a*abs(F(c['frequency']))for c,a in zip(curves,amplitudes)]
    for index,cell in enumerate(result['cells']):
        assert np.shape(cell['axis_error'])==(6,3,2)and len(cell['bounds'])==4
        period=(F(float(index/200)),F(float((index+1)/200)));assert cell['index']==index and F(cell['start'])==period[0]and F(cell['end'])==period[1];error=[[hermite.independent_cell(anchor,j,period,cap)for j in range(3)]for anchor,cap in zip(anchors,caps)];assert [[list(map(F,pair))for pair in axis]for axis in cell['axis_error']]==[[list(pair)for pair in axis]for axis in error];eta=[[max(abs(a),abs(b))+PAD for a,b in axis]for axis in error]
        for j in [0,1]:
            squared=sum((eta[i][j]**2 for i in range(3)),F(0));bound=cell['bounds'][j];assert F(bound)**2>=squared and F(math.nextafter(bound,-math.inf))**2<squared
        required=[sum((eta[i][0]for i in range(3,6)),F(0)),sum((eta[i][1]for i in range(3,6)),F(0))+(rates[4]+rates[5])*eta[3][0]+rates[5]*eta[4][0]+PAD]
        for observed,exact in zip(cell['bounds'][2:],required):assert F(observed)>=exact and F(math.nextafter(observed,-math.inf))<exact
        expected=gap(curves,snapshot['origin'],period,error);assert F(cell['ideal_gap_budget_m'])>=expected;assert F(cell['ideal_gap_budget_m'])-expected<F(1e-7);inside=F(snapshot['origin'])+period[1]<=1030;assert cell['inside_original_task']==inside and cell['ideal_cell_sufficient']==(inside and cell['ideal_gap_budget_m']<.005)
    maximum=0.
    for k,point in enumerate(result['forecast']):
        assert np.shape(point['native_mean_value_d1_d2'])==(6,3)and len(point['mean_rotation_wxyz'])==4 and len(point['mean_omega_coasting_axes'])==len(point['mean_alpha_coasting_axes'])==3
        tau=float(k/200);assert point['tau']==tau and point['cell']==min(k,199)and point['bounds']==result['cells'][min(k,199)]['bounds'];mean=[scalar(c,snapshot['origin'],tau)for c in curves]
        for stored,row in zip(point['native_mean_value_d1_d2'],mean):
            for v,exact in zip(stored,row):error=abs(mf(v)-exact);assert error<mf(PAD);maximum=max(maximum,float(error))
        rotation,omega,alpha=motion(mean);w,x,y,z=map(mf,point['mean_rotation_wxyz']);assert abs(w*w+x*x+y*y+z*z-1)<mf(PAD);observed=mp.matrix([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]);assert max(abs(observed[i,j]-rotation[i,j])for i in range(3)for j in range(3))<mf(PAD)
        for stored,exact in [(point['mean_omega_coasting_axes'],omega),(point['mean_alpha_coasting_axes'],alpha)]:assert max(abs(mf(a)-b)for a,b in zip(stored,exact))<mf(PAD)
    return maximum
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for name,digest in load(r/'independent_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==digest,name
    for name,digest in load(r/'original_output_freeze.json')['sha256'].items():assert sha(r/name)==digest,name
    receipt=load(r/'verified_input_receipt.json');assert receipt['pass_']
    for name,digest in receipt['sha256'].items():assert sha(r/name)==digest,name
    entries=load(r/'development_index.json')['cases'];inputs=load(r/'inputs/index.json')['cases'];assert len(entries)==len(inputs)==20;maximum=0.
    with(r/'independent_progress.jsonl').open('x')as f:
        for entry,first in zip(entries,inputs):
            assert entry['case']==first['case'];snapshot=load(r/'inputs'/first['file']);path=r/'cases'/entry['file'];assert sha(path)==entry['sha256'];result=load(path);error=verify_payload(snapshot,result);maximum=max(maximum,error);row={'case':entry['case'],'cells':200,'nodes':201,'max_nominal_value_d1_d2_error':error};f.write(json.dumps(row)+'\n');f.flush();os.fsync(f.fileno());print(json.dumps(row),flush=True)
    save(args.output,{'pass_':True,'GT_read':False,'cases':20,'exact_cells':4000,'nominal_nodes':4020,'all6_native_value_d1_d2_channels':True,'independent_Fraction_Hermite_systems_and_Bernstein':True,'independent80_digit_interval_whole_cell_geometry':True,'maximum_nominal_value_d1_d2_error':maximum,'all_node_R_omega_alpha_errors_below_original_PAD':True,'continuous_proof_not_from_sampling':True,'not_reproof_of_parent820694_certificates':True,'H_s':0,'landing_success':None,'not_actual_body_execution_or_reachable_window':True})


if __name__=='__main__':main()
