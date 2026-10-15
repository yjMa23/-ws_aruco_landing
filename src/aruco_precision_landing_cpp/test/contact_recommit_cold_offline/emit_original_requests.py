"""Emit exact original failed inputs; never reconstruct scene data or use a failed iterate as a seed."""
import argparse,hashlib,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--original',type=Path,required=True);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
m=json.loads(a.manifest.read_text());assert m['pass'];rows=[];identity=[]
for phase in ['validation','bounded']:
    directory=a.original/phase/'recommit_cases'
    for result in sorted(directory.glob('*_result.json')):
        data=json.loads(result.read_text())
        if data['raw']!=4:continue
        request=result.with_name(result.name.replace('_result','_prepared_request'))
        if not request.exists():request=result.with_name(result.name.replace('_result','_request'))
        for path in [request,result]:assert hashlib.sha256(path.read_bytes()).hexdigest()==m['files'][str(path.relative_to(a.original))]
        q=json.loads(request.read_text())['request'];assert data['attempts'][0].get('constraint_lower_bounds') is None
        assert all(row[-2:]==[0,0] for row in data['attempts'][0]['initial']['submitted_runtime_parameters'])
        rows.append((phase+'_'+result.name.removesuffix('_result.json'),q));identity.append({'stem':rows[-1][0],'request':str(request),'request_sha256':hashlib.sha256(request.read_bytes()).hexdigest(),'result_sha256':hashlib.sha256(result.read_bytes()).hexdigest(),'original_raw':4,'first_QP_failed_before_step':data['attempts'][0]['sqp_iterations']==1,'active_steps':q['active_steps']})
assert len(rows)==20 and len([r for r in identity if r['stem'].startswith('validation_')])==19
num=lambda x:repr(float(x));vec=lambda v:'{'+','.join(num(x) for x in v)+'}'
header='#pragma once\nstruct FrozenColdRequest { std::string stem; TerminalSolveRequest request; };\ninline std::vector<FrozenColdRequest> frozen_cold_requests() { std::vector<FrozenColdRequest> rows;\n'
for stem,q in rows:
    assert q['variant']==0 and q['known_synthetic'] and q['prediction_contract']=='EXACT_SYNTHETIC_NODES'
    assert q['physical33']==rows[0][1]['physical33']
    header+='{ TerminalSolveRequest r; r.parameters=TerminalNominalModel::synthetic_development_parameters();\n'
    header+='r.x0.position_com_ned_m='+vec(q['x0'][:3])+';r.x0.velocity_com_ned_mps='+vec(q['x0'][3:6])+';r.x0.orientation_body_frd_to_ned='+vec(q['x0'][6:])+';\n'
    header+='r.previous_control={'+num(q['previous_control'][0])+','+vec(q['previous_control'][1:])+'};\n'
    for field,key in [('expected_epoch','expected_epoch'),('request_sequence','request_sequence'),('request_time_s','request_time_s'),('fixed_terminal_time_s','fixed_terminal_time_s')]:header+='r.'+field+'='+repr(q[key])+';'
    header+='r.initial_node_index='+str(q.get('initial_node_index',0))+';\n'
    for field in ['epoch','epoch_origin_s','source_time_s','evaluation_time_s']:header+='r.trajectory.'+field+'='+repr(q[field])+';'
    for field in ['provenance','prediction_contract']:header+='r.trajectory.'+field+'='+json.dumps(q[field])+';'
    header+='r.trajectory.known_synthetic=true;r.trajectory.node_times_s='+vec(q.get('input_node_times_s',q['node_times_s']))+';\n'
    for node in q.get('input_deck_nodes',q['deck_nodes']):
        header+='r.trajectory.nodes.push_back({'+vec(node[:3])+','+vec(node[3:6])+','+vec(node[6:10])+','+vec(node[10:13])+','+vec(node[13:16])+','+vec(node[16:19])+'});\n'
    header+='rows.push_back({'+json.dumps(stem)+',r});}\n'
header+='return rows;}\ninline const std::array<double,33> frozen_cold_physical='+vec(rows[0][1]['physical33'])+';\n'
a.output.write_text(header);a.output.with_suffix('.identity.json').write_text(json.dumps(identity,indent=2)+'\n');print('original failed inputs 20 including all 19 validation raw4 preserved')
