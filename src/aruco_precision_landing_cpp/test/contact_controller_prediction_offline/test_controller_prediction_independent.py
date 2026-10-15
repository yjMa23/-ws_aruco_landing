"""Independent consumption current means/balls/39-42 and actual submitted nominal iterates."""
import argparse,csv,json,hashlib,importlib.util
from pathlib import Path
import numpy as np

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--export',type=Path,required=True);parser.add_argument('--actual',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();assert not args.output.exists();tests=Path(__file__).resolve().parents[1]
    point=module('controller_point_original',tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py');basis=module('controller_exact_original',tests/'contact_approach_offline/test_contact_approach_reference.py')
    packets=list(csv.DictReader((args.export/'packets.csv').open()));selected=list(csv.DictReader((args.export/'selected.csv').open()));lookup={(r['episode'],int(r['tick'])):r for r in packets};coarse={}
    for r in csv.DictReader((args.export/'coarse.csv').open()):
        if float(r['tau_s'])==0.:coarse[(r['episode'],int(r['tick']))]=r
    anchors={}
    for r in csv.DictReader((args.export/'dense.csv').open()):
        if float(r['tau_s'])==0.:anchors[(r['episode'],int(r['tick']))]=r
    rows=list(csv.DictReader((args.actual/'current_inputs.csv').open()));assert len(rows)==6010
    maximum=0.;positive=negative=0
    for full,nominal in zip(rows[::2],rows[1::2],strict=True):
        assert full['scene']==nominal['scene'] and full['tick']==nominal['tick'] and full['purpose']=='2' and nominal['purpose']=='3'
        key=selected[int(full['scene'])]['episode'],int(full['tick']);packet=lookup[key];accepted=packet['accepted']=='1'
        for r in [full,nominal]:assert (r['status']=='0')==accepted and (r['payload']=='1')==accepted
        if not accepted:negative+=1;assert all(np.isnan(float(full[f'input_{k}'])) for k in range(90));continue
        positive+=1;src=coarse[key];raw=anchors[key];a=np.array([float(full[f'input_{k}']) for k in range(90)]);b=np.array([float(nominal[f'input_{k}']) for k in range(90)])
        assert np.array_equal(a[:74],b[:74]) and np.array_equal(a[78:],b[78:]) and np.array_equal(b[74:78],np.zeros(4))
        q=np.array([float(src[k]) for k in ('qw','qx','qy','qz')]);position=np.array([float(src[k]) for k in ('px','py','pz')]);velocity=np.array([float(src[k]) for k in ('vx','vy','vz')]);w=np.array([float(src[k]) for k in ('wx','wy','wz')]);R=point.rotate(q);offset=R@np.array([0.,0.,.202]);body=point.multiply(q,np.array([0.,1.,0.,0.]))
        state=np.r_[position+offset,velocity+np.cross(w,offset),body];rate=point.rotate(body).T@w
        assert np.abs(a[:10]-state).max()<=1e-12 and np.abs(a[11:14]-rate).max()<=1e-12
        assert np.array_equal(a[70:74],[.0001]*4) and a[79]==.001 and a[80]==.0001
        assert a[74]==float(raw['position_m']) and a[75]==float(raw['velocity_mps']) and a[76]==float(raw['orientation_rad'])
        expected_omega_radius=float(raw['angular_velocity_radps'])+2*np.sin(float(raw['orientation_rad'])/2)*np.linalg.norm(w);assert abs(a[77]-expected_omega_radius)<=1e-12
        for r,vector in [(full,a),(nominal,b)]:
            expected=point.reference(vector)[1:82];actual=np.array([float(r[f'path_{k}']) for k in range(39)]+[float(r[f'terminal_{k}']) for k in range(42)]);delta=np.abs(expected-actual);maximum=max(maximum,float(delta.max()));assert np.all(delta<=1e-9+2e-12*np.abs(expected))
    assert positive==1997 and negative==1008
    full=json.loads((args.actual/'full_evaluation.json').read_text());nominal=json.loads((args.actual/'nominal_evaluation.json').read_text());assert full['status']==2 and full['reason']=='ROBUST_GAP_NECESSARY_SET_EMPTY' and not (args.actual/'full_result.json').exists()
    request=json.loads((args.actual/'nominal_request.json').read_text())['request'];result=json.loads((args.actual/'nominal_result.json').read_text());assert result['solver_called'] and request['known_synthetic'] is False and request['prediction_contract'].endswith('c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5')
    states=0;error=0.;p=np.array(request['physical33']);decks=np.array(request['deck_nodes'])
    for attempt in result['attempts']:
        if attempt.get('final_iterate') is None:continue
        final=attempt['final_iterate'];u=np.array(final['u']);z=np.array(final['z']);x=np.array(request['x0']);old=np.array(request['previous_control'])
        for k,command in enumerate(u):
            error=max(error,float(np.abs(z[k,:10]-x).max()),float(np.abs(z[k,10:]-old).max()));assert np.array_equal(final['submitted_runtime_parameters'][k],np.r_[decks[k],p,0.,0.]);x=basis.exact(z[k,:10],command,p,request['node_times_s'][k+1]-request['node_times_s'][k]);old=command;states+=1
    # Failed iterates retain their measured defect; only raw0 has the original validated bound.
    if result['raw']==0:assert error<=1e-8
    covered=0;minimum_path=minimum_terminal=None
    if nominal['has_witness']:
        roll=module('controller_rollout_original',tests/'contact_rollout_offline/test_contact_rollout_reference.py')
        scene=0;tick=nominal['source_tick'];episode=selected[scene]['episode'];dense=[]
        for r in csv.DictReader((args.export/'dense.csv').open()):
            if r['episode']==episode and int(r['tick'])==tick:dense.append(r)
        assert len(dense)==201;nodes=[];points=[];tau=[]
        for r in dense:
            t=float(r['tau_s']);tau.append(t);m=np.array([float(r[k]) for k in ('px','py','pz','vx','vy','vz','qw','qx','qy','qz')]);w=np.array([float(r[k]) for k in ('wx','wy','wz')]);nodes.append(np.r_[m,point.rotate(m[6:]).T@w,np.zeros(6)]);points.append(np.r_[t,m[:6],[float(r[k]) for k in ('ax','ay','az')],m[6:],w,[float(r[k]) for k in ('alphax','alphay','alphaz')],np.zeros(4),15])
        witness=json.loads((args.actual/'nominal_witness.json').read_text());final=result['attempts'][-1]['final_iterate'];assert witness['candidate']['u']==final['u']
        now=request['request_time_s'];row=np.r_[request['x0'],final['u'][0],request['previous_control'],nodes[0],p,[.0001]*4,[0.]*4,.001,.001,.0001,0.,5.,20.,3.,4.,2.,5.,3.,1.]
        packet=roll.basis.case(row,nodes=nodes,index=0,origin=now,tau=tau);packet['points']=points;packet['motion']=[2,5,3,1]
        coarse=request['epoch_origin_s']+np.array(request['node_times_s']);replay={'packet':packet,'initial':roll.coverage.use(0,now,now,row),'points':[(now+t,k) for k,t in enumerate(tau)],'holds':[[float(coarse[k+1]),*final['u'][k],.001,.0001] for k in range(request['active_steps'])],'terminal_begin':request['fixed_terminal_time_s']}
        plan=roll.rollout(replay);path,terminal,cells=roll.coverage.reference(plan);minimum_path=float(path.min());minimum_terminal=float(terminal.min());assert minimum_path>0 and minimum_terminal>0;covered=len(cells)
    out={'pass':True,'origin_pairs':3005,'Full_nominal_rows':6010,'accepted_pairs':positive,'H0_rejected_pairs':negative,'maximum_original39_42_difference':maximum,'actual_nominal_raw':result['raw'],'actual_nominal_status':nominal['status'],'actual_nominal_reason':nominal['reason'],'independent_iterate_states':states,'maximum_iterate_dynamics_difference':error,'measured_candidate_ms':nominal['elapsed_s']*1000,'measured_candidate_50ms_miss':nominal['elapsed_s']>.05,'independently_replayed_coverage_cells':covered,'minimum_independent_path':minimum_path,'minimum_independent_terminal':minimum_terminal,'commands':0,'plant_advances':0,'real_H_s':0,'runtime':False,'landing_success':None,'source_statistical_claim':'development source under original declared simulation grid-event assumption; no new independent probability qualification'}
    with args.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(out))
if __name__=='__main__':main()
