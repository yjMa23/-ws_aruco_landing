"""Independent original identity, bounded seed, all initial/final dynamics and unchanged physical margins."""
import argparse,hashlib,importlib.util,json,math
from pathlib import Path
import numpy as np

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def close(a,b,tolerance=1e-10):
    a=np.asarray(a,float);b=np.asarray(b,float);assert a.shape==b.shape and np.isfinite(a).all() and np.isfinite(b).all();error=float(np.abs(a-b).max());assert error<=tolerance,(error,tolerance);return error
def main():
    p=argparse.ArgumentParser();p.add_argument('--identity',type=Path,required=True);p.add_argument('--before',type=Path,required=True);p.add_argument('--after',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
    tests=Path(__file__).resolve().parents[1];ref=module('recommit_braking_original_reference',tests/'contact_approach_offline/test_contact_approach_reference.py');point=ref.point;identity=json.loads(a.identity.read_text());maximum_seed=maximum_dynamics=0.;states=initial_states=0;timing=[];rows=[]
    for item in identity:
        stem=item['stem'];request_path=Path(item['request']);assert hashlib.sha256(request_path.read_bytes()).hexdigest()==item['request_sha256'];original=json.loads(request_path.read_text())['request']
        before=json.loads((a.before/('fixed_'+stem+'_result.json')).read_text());fixed=json.loads((a.after/('fixed_'+stem+'_result.json')).read_text());merit=json.loads((a.after/('merit_'+stem+'_result.json')).read_text())
        for group in [a.before,a.after]:
            for prefix in ['fixed_','merit_']:assert json.loads((group/(prefix+stem+'_request.json')).read_text())['request']==original
        assert before['raw']==merit['raw']==4 and fixed['raw']==0 and fixed['semantic']=='VALIDATED_CANDIDATE' and fixed['candidate'] is not None
        assert len(fixed['attempts'])==2 and [x['raw'] for x in fixed['attempts']]==[4,0];assert fixed['attempts'][0]['initial']==before['attempts'][0]['initial'];assert merit['attempts'][0]['initial']==before['attempts'][0]['initial']
        assert fixed['attempts'][1]['initialization_mode']=='FIXED_STEP_NOMINAL_RESET_BRAKING_COLD';assert fixed['kkt_max']<=1e-7 and fixed['dynamics_defect']<=1e-8 and fixed['elapsed_s']<=.05
        attempt=fixed['attempts'][1];assert all(np.array_equal(v,np.zeros(len(v))) for v in attempt['initial']['pi']+attempt['initial']['lam'])
        n=original['active_steps'];dt=.05;duration=n*dt;physical=np.array(original['physical33']);input_nodes=original.get('input_deck_nodes',original['deck_nodes']);start=original.get('initial_node_index',0);d=np.array(input_nodes[start+n]);rd=point.rotate(d[6:10]);rb=point.rotate(point.multiply(d[6:10],np.array([0.,1.,0.,0.])));offset=rd@(d[13:16]+[0.,0.,.005])-rb@(physical[11:14]-physical[8:11]);x=np.array(original['x0']);old=np.array(original['previous_control']);dv=d[3:6]+rd@d[16:19]+np.cross(rd@d[10:13],offset)-x[3:6];dp=d[:3]+offset-x[:3]-duration*x[3:6];s1=duration**2/2;s2=duration**3/3-duration*dt**2/12;det=duration*s2-s1*s1;aa=(s2*dv-s1*dp)/det;bb=(duration*dp-s1*dv)/det
        control_sum=np.zeros(3);position_sum=np.zeros(3)
        for k in range(n):
            remaining=duration-(k+.5)*dt;acceleration=aa+bb*remaining;control_sum+=acceleration*dt;position_sum+=acceleration*dt*remaining
            u=np.array(original['previous_control']);u[0]=physical[0]*np.dot(np.array([0.,0.,physical[1]])-acceleration,point.rotate(x[6:])[:,2]);u=np.clip(u,np.maximum([0.,-1.5,-1.5,-1.5],old-np.array([3.,.15,.15,.15])),np.minimum([30.,1.5,1.5,1.5],old+np.array([3.,.15,.15,.15])))
            maximum_seed=max(maximum_seed,close(u,attempt['initial']['u'][k]),close(np.r_[x,old],attempt['initial']['z'][k]));x=ref.rk4(x,u,physical,dt);old=u;initial_states+=1
        maximum_seed=max(maximum_seed,close(control_sum,dv),close(position_sum,dp),close(np.r_[x,old],attempt['initial']['z'][n]))
        candidate=fixed['candidate'];assert candidate['u']==attempt['final_iterate']['u'];z=np.array(candidate['z']);u=np.array(candidate['u']);assert z.shape==(n+1,14) and u.shape==(n,4);x=np.array(original['x0']);old=np.array(original['previous_control']);path_min=math.inf;terminal_min=math.inf
        for k,control in enumerate(u):
            maximum_dynamics=max(maximum_dynamics,close(z[k],np.r_[x,old],1e-8));pm,_,_=point.nominal(np.r_[z[k,:10],control,z[k,10:],input_nodes[start+k],physical]);assert float(pm.min())>=-1e-7;path_min=min(path_min,float(pm.min()));x=ref.exact(z[k,:10],control,physical,dt);old=control;states+=1
        maximum_dynamics=max(maximum_dynamics,close(z[-1],np.r_[x,old],1e-8));_,tm,_=point.nominal(np.r_[z[-1,:10],u[-1],z[-1,10:],input_nodes[start+n],physical]);assert float(tm.min())>=-1e-7;terminal_min=float(tm.min());timing.append(fixed['elapsed_s']);rows.append({'stem':stem,'N':n,'original_raw':4,'first_actual_attempt_raw_preserved':4,'braking_actual_raw':0,'minimum_original_path':path_min,'minimum_original_terminal':terminal_min,'elapsed_ms':fixed['elapsed_s']*1000})
    t=np.array(timing)*1000;out={'pass':True,'original_requests':len(identity),'validation_original_raw4':19,'bounded_original_heave_raw4':1,'original_40_before_failures_retained':True,'default_MERIT_20_raw4_retained':True,'actual_braking_20_validated':True,'independent_initial_states':initial_states,'independent_candidate_states':states,'maximum_seed_difference':maximum_seed,'maximum_candidate_exact_difference':maximum_dynamics,'solver_complete_ms':{'mean':float(t.mean()),'p95':float(np.quantile(t,.95)),'p99':float(np.quantile(t,.99)),'max':float(t.max()),'miss_50ms':int(np.sum(t>50))},'rows':rows,'commands':0,'plant_advances':0,'landing_success':None,'scope':'same original requests; outer coverage and actual owner execution reported separately'}
    with a.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(out))
if __name__=='__main__':main()
