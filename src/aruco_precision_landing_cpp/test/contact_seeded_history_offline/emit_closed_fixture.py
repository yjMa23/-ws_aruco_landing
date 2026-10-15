import argparse,hashlib,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();rows=[];hashes={}
for scene in range(5):
    group=[]
    for f in a.cases.glob(f'method_5_scene_{scene}_tick_*_attempt_0_request.json'):
        q=json.loads(f.read_text())['request']
        if q['active_steps'] not in [17,18,19,20]:continue
        assert q['variant']==1;fields=f.name.split('_');stem=f.name.removesuffix('_request.json')
        group.append((q['request_sequence'],stem,scene,int(fields[5]),q))
        for x in [f,f.with_name(f.name.replace('_request','_result'))]:hashes[x.name]=hashlib.sha256(x.read_bytes()).hexdigest()
    group.sort();assert [r[4]['active_steps'] for r in group]==[20,19,18,17] and [r[0] for r in group]==[1,2,3,4];rows+=group
text='#pragma once\ninline const std::vector<FrozenVariantRequest> frozen_closed_requests{\n'
for seq,stem,scene,cycle,q in rows:
    text+='{"'+stem+'",5,'+str(scene)+','+str(cycle)+','+str(seq)+','+repr(q['fixed_terminal_time_s'])+',1,{'+','.join(repr(x) for x in q['x0'])+'},{'+','.join(repr(x) for x in q['previous_control'])+'}},\n'
text+='};\n';a.output.write_text(text);a.output.with_suffix('.sha.json').write_text(json.dumps(hashes,indent=2)+'\n');print('Frozen actual closed-loop requests 20 / all five N17 FAIL preserved')
