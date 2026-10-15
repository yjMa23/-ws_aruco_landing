import argparse,hashlib,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--prior',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
records=json.loads((a.prior/'remaining_failures_tracking_only_manifest.json').read_text());digests={Path(row['path']).name:row['sha256'] for row in records}
number=lambda x:repr(float(x));vector=lambda v:'{'+','.join(number(x) for x in v)+'}'
text='#pragma once\nstruct FrozenVerticalRequest { std::string name; TerminalSolveRequest request; };\ninline std::vector<FrozenVerticalRequest> frozen_vertical_requests() { std::vector<FrozenVerticalRequest> rows;\n'
requests=sorted((a.prior/'remaining_failures_tracking_only').glob('*_request.json'));assert len(requests)==6
for path in requests:
 assert hashlib.sha256(path.read_bytes()).hexdigest()==digests[path.name]
 q=json.loads(path.read_text())['request'];assert q['variant']==3 and q['known_synthetic']
 text+='{ TerminalSolveRequest r; r.parameters=TerminalNominalModel::synthetic_development_parameters();\n'
 text+='r.x0.position_com_ned_m='+vector(q['x0'][:3])+';r.x0.velocity_com_ned_mps='+vector(q['x0'][3:6])+';r.x0.orientation_body_frd_to_ned='+vector(q['x0'][6:])+';\n'
 text+='r.previous_control={'+number(q['previous_control'][0])+','+vector(q['previous_control'][1:])+'};r.variant=TerminalNmpcVariant::kNoTerminalAttitude;\n'
 for key in ['expected_epoch','request_sequence','request_time_s','fixed_terminal_time_s']:text+='r.'+key+'='+repr(q[key])+';'
 text+='r.initial_node_index='+str(q.get('initial_node_index',0))+';\n'
 for key in ['epoch','epoch_origin_s','source_time_s','evaluation_time_s']:text+='r.trajectory.'+key+'='+repr(q[key])+';'
 for key in ['provenance','prediction_contract']:text+='r.trajectory.'+key+'='+json.dumps(q[key])+';'
 text+='r.trajectory.known_synthetic=true;r.trajectory.node_times_s='+vector(q.get('input_node_times_s',q['node_times_s']))+';\n'
 for node in q.get('input_deck_nodes',q['deck_nodes']):text+='r.trajectory.nodes.push_back({'+vector(node[:3])+','+vector(node[3:6])+','+vector(node[6:10])+','+vector(node[10:13])+','+vector(node[13:16])+','+vector(node[16:19])+'});\n'
 text+='rows.push_back({'+json.dumps(path.name.removesuffix('_request.json'))+',r});}\n'
text+='return rows;}\ninline const std::array<double,33> frozen_vertical_physical='+vector(q['physical33'])+';\n'
a.output.write_text(text)
