"""Rebuild original source/offset1 propagated balls and all continuous cells of the same failed requests."""
import argparse,hashlib,importlib.util,json,math
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--identity',type=Path,required=True);p.add_argument('--sources',type=Path,required=True);p.add_argument('--actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists();tests=Path(__file__).resolve().parents[1];spec=importlib.util.spec_from_file_location('same_original_outer_rollout',tests/'contact_rollout_offline/test_contact_rollout_reference.py');roll=importlib.util.module_from_spec(spec);spec.loader.exec_module(roll);point=roll.point
    maximum=0.;cells=states=0;timing=[];rows=[]
    for item in json.loads(a.identity.read_text()):
        stem='outer_'+item['stem'];q=json.loads((a.actual/(stem+'_request.json')).read_text())['request'];original=Path(item['request']);assert hashlib.sha256(original.read_bytes()).hexdigest()==item['request_sha256'];assert q==json.loads(original.read_text())['request'];evaluation=json.loads((a.actual/(stem+'_evaluation.json')).read_text());assert evaluation['status']==5 and evaluation['witness'] and evaluation['elapsed_s']<=.05 and evaluation['commands']==evaluation['plant_advances']==0
        source=json.loads((a.sources/f"common_scene_{evaluation['scene']}_tick_{evaluation['tick']}.json").read_text());raw=np.array(source['points']);assert source['origin']==q['source_time_s'] and raw.shape==(201,19);nodes=[];points=[]
        for r in raw:
            m=r[2:15];nodes.append(np.r_[m[:10],point.rotate(m[6:10]).T@m[10:13],np.zeros(6)]);points.append(np.r_[r[1],m[:6],np.zeros(3),m[6:10],m[10:13],np.zeros(3),r[15:19],15])
        result=json.loads((a.actual/(stem+'_result.json')).read_text());witness=json.loads((a.actual/(stem+'_witness.json')).read_text());assert result['raw']==0 and result['candidate'] is None and witness['candidate'] is not None;assert result['attempts'][0]['raw']==4 and result['attempts'][1]['initialization_mode']=='FIXED_STEP_NOMINAL_RESET_BRAKING_COLD';candidate=witness['candidate'];assert candidate['u']==result['attempts'][-1]['final_iterate']['u'];n=q['active_steps'];start=q.get('initial_node_index',0);u=np.array(candidate['u']);physical=np.array(q['physical33']);error=np.full(4,.0001)
        if start:
            for j in range(10):
                dt=raw[j+1,0]-raw[j,0];theta=min(math.pi,error[2]+.0001*dt+1e-10);acc=.001/physical[0]+(abs(q['previous_control'][0])+.001)/physical[0]*min(2.,theta);error=np.array([error[0]+error[1]*dt+acc*dt*dt/2+1e-10,error[1]+acc*dt+1e-10,theta,.0001])
        now=q['request_time_s'];row=np.r_[q['x0'],u[0],q['previous_control'],nodes[start*10],physical,error,[.0001]*4,.001,.001,.0001,0.,5.,20.,3.,4.,5.,2.,3.,1.];packet=roll.basis.case(row,nodes=nodes,index=start*10,origin=source['origin'],tau=raw[:,1]);packet['points']=points;packet['motion']=[5,2,3,1];replay={'packet':packet,'initial':roll.coverage.use(start*10,now,now,row),'points':[(float(r[0]),j) for j,r in enumerate(raw) if r[0]>=now and r[0]<=q['fixed_terminal_time_s']],'holds':[[float(q['epoch_origin_s']+q['input_node_times_s'][start+k+1]),*u[k],.001,.0001] for k in range(n)],'terminal_begin':q['fixed_terminal_time_s']};plan=roll.rollout(replay);path,terminal,cell_rows=roll.coverage.reference(plan);saved=json.loads((a.actual/(stem+'_coverage.json')).read_text());delta=float(np.max(np.abs(np.r_[path,terminal]-np.r_[saved['path'],saved['terminal']])));maximum=max(maximum,delta);assert delta<=1e-9+2e-12*np.max(np.abs(np.r_[path,terminal]));assert roll.coverage.resolution(path) and roll.coverage.resolution(terminal);cells+=len(cell_rows)
        z=np.array(candidate['z']);old=np.array(q['previous_control']);x=np.array(q['x0'])
        for k,control in enumerate(u):
            assert np.max(np.abs(z[k]-np.r_[x,old]))<=1e-8;x=roll.coverage.exact(z[k,:10],control,physical,.05);old=control;states+=1
        assert np.max(np.abs(z[-1]-np.r_[x,old]))<=1e-8;timing.append(evaluation['elapsed_s']*1000);rows.append({'stem':item['stem'],'offset':start,'source_time':source['origin'],'now':now,'initial_ball':error.tolist(),'cells':len(cell_rows),'min_path':float(path.min()),'min_terminal':float(terminal.min()),'candidate_ms':timing[-1]})
    times=np.array(timing);out={'pass':True,'same_original_20_requests':True,'original_validation_raw4':19,'bounded_heave_raw4':1,'continuous_cells':cells,'independent_candidate_states':states,'maximum_continuous_margin_difference':maximum,'complete_candidate_ms':{'mean':float(times.mean()),'p95':float(np.quantile(times,.95)),'p99':float(np.quantile(times,.99)),'max':float(times.max()),'miss50':int(np.sum(times>50))},'rows':rows,'commands':0,'plant_advances':0,'landing_success':None,'real_H_s':0}
    with a.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(out))
if __name__=='__main__':main()
