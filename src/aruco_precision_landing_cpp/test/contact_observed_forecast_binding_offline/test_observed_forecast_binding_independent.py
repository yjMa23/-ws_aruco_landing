"""Independent source binding, same failed inputs and actual nominal numerical/coverage replay."""
import argparse,csv,hashlib,importlib.util,json
from pathlib import Path
import numpy as np

def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def read(path):return json.loads(path.read_text())
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--before',type=Path,required=True);parser.add_argument('--actual',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();assert not args.output.exists()
    tests=Path(__file__).resolve().parents[1];point=module('binding_original_point',tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py');basis=module('binding_exact_basis',tests/'contact_approach_offline/test_contact_approach_reference.py');roll=module('binding_original_rollout',tests/'contact_rollout_offline/test_contact_rollout_reference.py')
    assert (args.before/'source_points.csv').read_bytes()==(args.actual/'source_points.csv').read_bytes()
    src=list(csv.DictReader((args.actual/'source_points.csv').open()));assert len(src)==201
    for kind in ('full','nominal'):
        old=read(args.before/(kind+'_evaluation.json'));new=read(args.actual/(kind+'_evaluation.json'))
        assert old['status']==0 and old['packet_artifact_id']!=old['trajectory_provenance']
        assert new['packet_artifact_id']==new['trajectory_provenance']==old['trajectory_provenance']
        assert old['source_points']==new['source_points']==201 and new['commands']==new['plant_advances']==0
        assert (args.before/(kind+'_request.json')).read_bytes()==(args.actual/(kind+'_request.json')).read_bytes()
    full=read(args.actual/'full_evaluation.json');assert full['status']==2 and full['reason']=='ROBUST_GAP_NECESSARY_SET_EMPTY' and not (args.actual/'full_result.json').exists()
    req=read(args.actual/'nominal_request.json')['request'];res=read(args.actual/'nominal_result.json');evaluation=read(args.actual/'nominal_evaluation.json')
    assert req['known_synthetic'] is False and res['solver_called'] and res['raw']==0 and res['candidate'] is None
    p=np.array(req['physical33']);d=np.array(req['deck_nodes']);n=req['active_steps'];maximum=0.;states=0
    for attempt in res['attempts']:
        final=attempt['final_iterate'];z=np.array(final['z']);u=np.array(final['u']);x=np.array(req['x0']);old=np.array(req['previous_control'])
        for k,control in enumerate(u):
            delta=max(float(np.abs(z[k,:10]-x).max()),float(np.abs(z[k,10:]-old).max()));maximum=max(maximum,delta)
            assert np.array_equal(final['submitted_runtime_parameters'][k],np.r_[d[k],p,0.,0.])
            path,_,_=point.nominal(np.r_[z[k,:10],control,z[k,10:],d[k],p]);assert path.min()>=-1e-8
            x=basis.exact(z[k,:10],control,p,req['node_times_s'][k+1]-req['node_times_s'][k]);old=control;states+=1
        _,terminal,_=point.nominal(np.r_[z[-1,:10],old,old,d[-1],p]);assert terminal.min()>=-1e-8
    assert maximum<=1e-8
    covered=0;min_path=min_terminal=None
    if evaluation['has_witness']:
        witness=read(args.actual/'nominal_witness.json');final=res['attempts'][-1]['final_iterate'];assert witness['candidate']['u']==final['u']
        nodes=[];packet_points=[];tau=[]
        for s in src:
            m=np.array([float(s[k]) for k in ('px','py','pz','vx','vy','vz','qw','qx','qy','qz')]);w=np.array([float(s[k]) for k in ('wx','wy','wz')]);t=float(s['tau_s']);tau.append(t)
            nodes.append(np.r_[m,point.rotate(m[6:]).T@w,np.zeros(6)])
            packet_points.append(np.r_[t,m[:6],[float(s[k]) for k in ('ax','ay','az')],m[6:],w,[float(s[k]) for k in ('alphax','alphay','alphaz')],np.zeros(4),15])
            assert float(s['position_m'])>=.05199825531284588
        now=req['request_time_s'];row=np.r_[req['x0'],final['u'][0],req['previous_control'],nodes[0],p,[.0001]*4,[0.]*4,.001,.001,.0001,0.,5.,20.,3.,4.,2.,5.,3.,1.]
        packet=roll.basis.case(row,nodes=nodes,index=0,origin=now,tau=tau);packet['points']=packet_points;packet['motion']=[2,5,3,1]
        coarse=req['epoch_origin_s']+np.array(req['node_times_s']);request={'packet':packet,'initial':roll.coverage.use(0,now,now,row),'points':[(now+t,k) for k,t in enumerate(tau)],'holds':[[float(coarse[k+1]),*final['u'][k],.001,.0001] for k in range(n)],'terminal_begin':req['fixed_terminal_time_s']}
        plan=roll.rollout(request);path,terminal,cells=roll.coverage.reference(plan);assert path.min()>0 and terminal.min()>0;covered=len(cells);min_path=float(path.min());min_terminal=float(terminal.min())
    result={'pass':True,'same_original_failed_request_bytes':True,'source_201_bytes_unchanged':sha(args.actual/'source_points.csv'),'only_packet_trace_id_changed':True,'full_necessary_empty_preserved':True,'independent_iterate_states':states,'maximum_numerical_dynamics_difference':maximum,'independent_coverage_cells':covered,'minimum_independent_path':min_path,'minimum_independent_terminal':min_terminal,'nominal_raw':res['raw'],'has_witness':evaluation['has_witness'],'measured_workflow_ms':evaluation['elapsed_s']*1000,'original_50ms_miss':evaluation['elapsed_s']>.05,'commands':0,'plant_advances':0,'real_H_s':0,'landing_success':None}
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(result))
if __name__=='__main__':main()
