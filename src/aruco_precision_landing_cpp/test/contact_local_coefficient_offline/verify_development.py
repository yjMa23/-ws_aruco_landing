"""Independent retained-leaf replay: Fraction duals, 70-digit derivatives, no solver/GT."""
import argparse,csv,hashlib,importlib.util,json,lzma,math,os,sys
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
parent_path=Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline/verify_development.py'
loader=importlib.util.spec_from_file_location('retained_independent',parent_path);parent=importlib.util.module_from_spec(loader);loader.loader.exec_module(parent)
I=parent.I;TAUS=(.05,.25,1.);mm=parent.mm;load=parent.load;sha=parent.sha;save=parent.save
mp.mp.dps=70


def up(value):
    f=float(value);return float(np.nextafter(f,np.inf))if F(f)<value else f
def independent_faces(ranges,gamma):
    matrices=[];rhs=[];g=F(gamma)
    for coefficient,product,limits in zip([2,3],[4,5],ranges):
        lower,upper=map(F,limits)
        entries=[(1,0,0,upper),(-1,0,0,-lower),(-g,-1,g*lower,-g*lower),(g,-1,g*upper,g*upper),(g,1,-g*upper,g*upper),(-g,1,-g*lower,-g*lower)]
        for c,e,v,b in entries:
            exact=[F(0)]*7;exact[coefficient]=F(c);exact[product]=F(e);exact[6]=F(v);row=list(map(float,exact));padding=sum((abs(x-F(y))for x,y in zip(exact,row)),F(0));stored=up(F(b)+padding);assert F(stored)>=F(b)+padding;matrices.append(row);rhs.append(stored)
    return np.array(matrices),np.array(rhs)
def future_recipe(spec,origin,derivative,tau):
    s=I(origin)+I(tau)-I(spec['reference']);basis=parent.rows(s,spec['frequency'],spec['harmonic'])[derivative];q=[];intervals=[];error=I()
    for j,scale in enumerate(spec['scale']):
        item=basis[j]*I(scale)if j<6 else I();middle=float(item.midpoint());q.append(middle);intervals.append(item);error=error+I((item-I(middle)).magnitude())
    pad=float((error+I(parent.remainder(s,spec['radius'],spec['amplitude'],derivative))+I(2e-10)).hi)
    return np.array(q),pad,intervals
def future_precision(spec,absolute,derivative,intervals,pad,cache):
    key=('derivative',F(absolute),spec['reference'],spec['frequency'],spec['harmonic'])
    if key not in cache:
        s=mp.mpf(key[1].numerator)/key[1].denominator-mm(spec['reference']);w=mm(spec['frequency']);sn=mp.sin(w*s);cs=mp.cos(w*s)
        cache[key]=[[1,s,sn,cs-1,s*cs,-s*sn,0],[0,1,w*cs,-w*sn,cs-w*s*sn,-sn-w*s*cs,0],[0,0,-w*w*sn,-w*w*cs,-2*w*sn-w*w*s*cs,-2*w*cs+w*w*s*sn,0]]if spec['harmonic']else[[1,s],[0,1],[0,0]]
    errors=[]
    for base,scale,interval in zip(cache[key][derivative],spec['scale'],intervals):
        value=base*mm(scale);assert mm(interval.lo)<=value<=mm(interval.hi);errors.append(abs(value-mm(interval.midpoint())))
    elapsed=abs(F(absolute)-F(spec['reference']));factor=[elapsed**2,2*elapsed+3*elapsed**2,2+12*elapsed+9*elapsed**2][derivative];rem=F(spec['amplitude'])*F(spec['radius'])**2*factor/2
    assert mm(pad)>=mp.mpf(rem.numerator)/rem.denominator+sum(errors)+mm(2e-10)
    return max(map(float,errors))
def verify_axis(history,old,result,origin,cache):
    assert old['complete']and not old['frontier']and result['complete'];assert result['parent_leaves']==old['leaves'];assert [x['parent_leaf']for x in result['nodes']]==old['leaves'];kept=[];lower=np.full((3,3),np.inf);upper=-lower.copy();certificates=0;maximum=0.;fallbacks=0;pruned=0;n_history=len(history['times'])
    for number,node in enumerate(result['nodes']):
        spec=old['nodes'][node['parent_leaf']]['spec'];a,b,history_intervals,history_pad=parent.matrix_replay(history,spec);used_history=set();updated=dict(spec)
        for event in node['events']:assert event['first_status']==4 and event['replacement_method']=='highs-ipm'and event['replacement_status']==0
        def used(pairs):used_history.update(i%n_history for i,v in pairs if 0<=i<2*n_history and v>0)
        if spec['harmonic']:
            assert len(node['coefficients'])==2;ranges=[]
            for coordinate,record in zip([2,3],node['coefficients']):
                assert record['coordinate']==coordinate and len(record['dual'])==2;q=np.eye(7)[coordinate];negative=parent.exact(a,b,record['dual'][0],-q);positive=parent.exact(a,b,record['dual'][1],q);limits=[max(-1.,-up(negative)),min(1.,up(positive))];assert record['lower']==limits[0]and record['upper']==limits[1];ranges.append(limits);certificates+=2
                for pair in record['dual']:used(pair)
            assert ranges==node['ranges'];fallback=any(l>u for l,u in ranges);assert node['coefficient_contradiction_fallback']==fallback
            if fallback:assert node['cap']==spec['amplitude'];fallbacks+=1
            else:
                c,d=[max(abs(l),abs(u))for l,u in ranges];cap=min(spec['amplitude'],float((I(spec['amplitude'])*(I(c).square()+I(d).square()).root()).hi));assert node['cap']==cap
                if cap<spec['amplitude']:assert F(cap)**2>=F(spec['amplitude'])**2*(F(c)**2+F(d)**2)
                updated['amplitude']=cap;a,b,history_intervals,history_pad=parent.matrix_replay(history,updated);extra,rhs=independent_faces(ranges,spec['product_factor']);a=np.r_[a,extra];b=np.r_[b,rhs]
        else:assert node['coefficients']==[]and node['ranges']==[]and node['cap']==0. and not node['coefficient_contradiction_fallback']
        assert updated['scale']==spec['scale'];phase=parent.exact(a,b,node['phase_dual']);used(node['phase_dual']);certificates+=1
        if node['kind']=='EXACT_DUAL_PRUNED':assert phase>F(1e-10)and F(node['phase_lower'])<=phase;pruned+=1
        else:
            assert node['kind']=='RETAINED'and len(node['support'])==9;kept.append(number)
            for support, (derivative,k)in zip(node['support'],[(d,k)for d in range(3)for k in range(3)]):
                assert support['derivative']==derivative and support['tau']==TAUS[k];q,pad,intervals=future_recipe(updated,origin,derivative,TAUS[k]);maximum=max(maximum,future_precision(updated,F(origin)+F(TAUS[k]),derivative,intervals,pad,cache));negative=parent.exact(a,b,support['dual'][0],-q)+F(pad);positive=parent.exact(a,b,support['dual'][1],q)+F(pad);offset=F(spec['offset'])if derivative==0 else F(0)
                assert F(support['lower'])<=offset-negative and F(support['upper'])>=offset+positive;assert offset-negative-F(support['lower'])<F(1e-8)and F(support['upper'])-offset-positive<F(1e-8)
                lower[derivative,k]=min(lower[derivative,k],support['lower']);upper[derivative,k]=max(upper[derivative,k],support['upper']);certificates+=2
                for pair in support['dual']:used(pair)
        for index in used_history:maximum=max(maximum,parent.high_precision_basis(updated,F(history['times'][index]),history_intervals,index,cache,history_pad[index]))
    assert kept==result['kept']and kept;np.testing.assert_array_equal(lower,result['lower']);np.testing.assert_array_equal(upper,result['upper']);best=min(kept,key=lambda i:result['nodes'][i]['phase_value']);spec=old['nodes'][result['nodes'][best]['parent_leaf']]['spec'];curve=result['curve'];assert all(curve[k]==spec[k]for k in ['reference','offset','frequency','harmonic']);coeff=curve['coefficients'];assert len(coeff)==4 and np.isfinite(coeff).all()
    for i in range(1,4):assert abs(coeff[i])<=spec['scale'][i]+1e-12 if i<len(spec['scale'])else coeff[i]==0.
    for k,tau in enumerate(TAUS):
        value=precision_curve(curve,float(origin+tau))
        for derivative in range(3):assert abs(value[derivative]-mm(result['mean'][derivative][k]))<mm(1e-9)
    assert abs(mm(result['mean'][0][0])-(mm(lower[0,0])+mm(upper[0,0]))/2)<mm(1e-9)
    return {'parent_leaves':len(old['leaves']),'retained_leaves':len(kept),'new_pruned_leaves':pruned,'contradiction_fallbacks':fallbacks,'exact_certificates':certificates,'maximum_used_basis_midpoint_error':maximum}
def precision_curve(curve,t):
    s=mm(t)-mm(curve['reference']);a,b,c,d=map(mm,curve['coefficients']);w=mm(curve['frequency']);value=mm(curve['offset'])+a+b*s;rate=b;acc=mp.mpf(0)
    if curve['harmonic']:value+=c*mp.sin(w*s)+d*(mp.cos(w*s)-1);rate+=w*c*mp.cos(w*s)-w*d*mp.sin(w*s);acc=-w*w*c*mp.sin(w*s)-w*w*d*mp.cos(w*s)
    return [value,rate,acc]
def cross(a,b):return mp.matrix([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]])
def motion(mean):
    y,r,p=[mm(x[0])for x in mean[3:]];yd,rd,pd=[mm(x[1])for x in mean[3:]];ydd,rdd,pdd=[mm(x[2])for x in mean[3:]];l=mp.diag([1,-1,-1]);rz=mp.matrix([[mp.cos(y),-mp.sin(y),0],[mp.sin(y),mp.cos(y),0],[0,0,1]]);rx=mp.matrix([[1,0,0],[0,mp.cos(r),-mp.sin(r)],[0,mp.sin(r),mp.cos(r)]]);ry=mp.matrix([[mp.cos(p),0,mp.sin(p)],[0,1,0],[-mp.sin(p),0,mp.cos(p)]]);ez=mp.matrix([0,0,1]);a=rz*mp.matrix([1,0,0]);b=rz*rx*mp.matrix([0,1,0]);return l*rz*rx*ry,l*(yd*ez+rd*a+pd*b),l*(ydd*ez+rdd*a+pdd*b+rd*yd*cross(ez,a)+pd*yd*cross(ez,b)+pd*rd*cross(a,b))
def verify_forecasts(axes,origin,points):
    assert len(points)==3
    for k,(tau,point)in enumerate(zip(TAUS,points)):
        mean=[[axis['mean'][d][k]for d in range(3)]for axis in axes];lo=[[axis['lower'][d][k]for d in range(3)]for axis in axes];hi=[[axis['upper'][d][k]for d in range(3)]for axis in axes];assert point['tau']==tau and point['native_mean_value_d1_d2']==mean and point['native_lower_value_d1_d2']==lo and point['native_upper_value_d1_d2']==hi;rotation,omega,alpha=motion(mean)
        for observed,expected in [(point['mean_omega_coasting_axes'],omega),(point['mean_alpha_coasting_axes'],alpha)]:assert max(abs(mm(a)-b)for a,b in zip(observed,expected))<mm(1e-11)
        w,x,y,z=map(mm,point['mean_rotation_wxyz']);assert abs(w*w+x*x+y*y+z*z-1)<mm(1e-12);stored=mp.matrix([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]);assert max(abs(stored[i,j]-rotation[i,j])for i in range(3)for j in range(3))<mm(1e-12)
        rad=[[max(abs(mm(l)-mm(m)),abs(mm(h)-mm(m)))for l,h,m in zip(lr,hr,mr)]for lr,hr,mr in zip(lo,hi,mean)];balls=[mp.sqrt(sum(rad[i][0]**2 for i in range(3))),mp.sqrt(sum(rad[i][1]**2 for i in range(3))),sum(rad[i][0]for i in range(3,6)),sum(rad[i][1]for i in range(3,6))+(abs(mm(mean[4][1]))+abs(mm(mean[5][1])))*rad[3][0]+abs(mm(mean[5][1]))*rad[4][0]]
        for actual,expected in zip(point['conservative_state_balls'],balls):assert mm(actual)>=expected+mm(2e-10)and mm(actual)-expected<mm(1e-8)
        expected=parent.independent_gap([x[0]for x in mean],[x[0]for x in lo],[x[0]for x in hi]);assert mm(point['ideal_gap_budget_m'])>=expected and mm(point['ideal_gap_budget_m'])-expected<mm(1e-8);inside=F(origin)+F(tau)<=1030;assert point['inside_original_task']==inside and point['ideal_point_sufficient']==(inside and point['ideal_gap_budget_m']<.005)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1];p=root/'build/contact_retained_halfspace_20261019'
    for filename in ['protocol_before_code.json','implementation_freeze.json','independent_protocol_before_execution.json']:
        for name,digest in load(r/filename)['sha256'].items():assert sha(root/name)==digest,name
    for name,digest in load(r/'original_output_freeze.json')['sha256'].items():assert sha(r/name)==digest,name
    parent.verify_frozen_outputs(p);assert load(p/'independent_report.json')['all_trees_complete'];index=load(r/'development_index.json');old_index=load(p/'development_index.json');assert index['complete']and len(index['cases'])==len(old_index['cases'])==20;raw=list(csv.DictReader((p/'inputs/observations.csv').open()));proofs=[]
    with(r/'independent_progress.jsonl').open('x')as progress:
        for entry,previous in zip(index['cases'],old_index['cases']):
            assert all(entry[key]==previous[key]for key in ['case','episode','tick']);directory=r/'cases'/entry['case'];job=load(directory/'input.json');assert sha(directory/'input.json')==entry['input_sha256']==previous['input_sha256'];prefix=[x for x in raw if x['episode']==entry['episode']and int(x['tick'])<=entry['tick']];assert len(prefix)==entry['tick']+1;parent.raw_replay(job,prefix);cache={};axes=[]
            for axis in range(6):
                filename='axis'+str(axis)+'.json.xz';path=directory/filename;old_path=p/'cases'/entry['case']/filename;assert sha(path)==entry['axis_sha256'][filename]and sha(old_path)==previous['axis_result_sha256'][filename];old=load(old_path);result=load(path);proof=verify_axis(job['axes'][axis],old,result,job['origin'],cache);proof.update(case=entry['case'],axis=axis);proofs.append(proof);axes.append(result);progress.write(json.dumps(proof)+'\n');progress.flush();os.fsync(progress.fileno());print(json.dumps(proof),flush=True)
            verify_forecasts(axes,job['origin'],entry['forecasts']);assert entry['H_s']==0 and entry['landing_success']is None and entry['not_actual_body_relative_or_execution_qualified']
    save(args.output,{'pass_':True,'GT_read':False,'cases':20,'channels':120,'parent_leaves':sum(x['parent_leaves']for x in proofs),'retained_leaves':sum(x['retained_leaves']for x in proofs),'new_pruned_leaves':sum(x['new_pruned_leaves']for x in proofs),'contradiction_fallbacks':sum(x['contradiction_fallbacks']for x in proofs),'exact_certificates':sum(x['exact_certificates']for x in proofs),'maximum_used_basis_midpoint_error':max(x['maximum_used_basis_midpoint_error']for x in proofs),'basis_scope':'70_DIGITS_ALL_NONZERO_DUAL_HISTORY_ROWS_AND_ALL_THREE_DERIVATIVE_FUTURE_OBJECTIVES','complete_parent_partition_referenced':True,'raw_histories_and_noise_checked':True,'continuous_nominal_curve_checked':True,'native_motion_and_four_balls_checked':60,'point_gap_checks':60,'H_s':0,'landing_success':None,'not_actual_body_relative_or_execution_qualified':True,'not_full_float_program_formal':True})


if __name__=='__main__':main()
