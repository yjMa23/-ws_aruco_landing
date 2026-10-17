"""Emit only SHA-verified original request prefixes and rejected stored iterates."""
import argparse,hashlib,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();m=json.loads(a.manifest.read_text());digests={r['file']:r['sha256']for r in m['files']}
def read(name):
 path=a.frozen/name;assert hashlib.sha256(path.read_bytes()).hexdigest()==digests[name];return json.loads(path.read_text())
def array(values):return '{'+','.join(repr(v)for v in values)+'}'
rows=[];targets=[];starts=[];rejected=[]
for group in m['groups']:
 starts.append(len(rows))
 for name in group['ordered_request_names']:
  q=read(name)['request'];stem=name.removesuffix('_request.json');parts=stem.split('_');assert q['variant']==2 and q['request_time_s']==1000+.05*int(parts[5]);rows.append('{'+json.dumps(stem)+','+','.join(map(str,[int(parts[1]),int(parts[3]),int(parts[5]),q['request_sequence'],q['fixed_terminal_time_s'],q['variant']]))+','+array(q['x0'])+','+array(q['previous_control'])+'}')
 targets.append(len(rows)-1);r=read(group['target']+'_result.json')
 if r['raw']==0 and r['failure_reason']=='candidate contains raw negative support gap':
  z=r['attempts'][-1]['final_iterate']['z'];u=r['attempts'][-1]['final_iterate']['u'];rejected.append('{'+str(targets[-1])+','+repr(r['kkt_max'])+','+repr(r['elapsed_s'])+',{'+','.join(array(v)for v in z)+'},{'+','.join(array(v)for v in u)+'}}')
text='''#pragma once
#include <array>
#include <vector>
#include <string>
#include <cstdint>
struct FrozenVariantRequest {std::string stem; int method,scene,cycle; std::uint64_t sequence; double terminal; int variant; std::array<double,10> x; std::array<double,4> previous;};
inline const std::vector<FrozenVariantRequest> frozen_variant_requests{
'''+',\n'.join(rows)+'\n};\ninline const std::array<int,15> frozen_first_indices{};\ninline const std::vector<int> adjacent_group_starts'+array(starts)+';\ninline const std::vector<int> adjacent_target_indices'+array(targets)+''';
struct FrozenRejectedIterate {int row; double kkt,elapsed; std::vector<std::array<double,14>> z; std::vector<std::array<double,4>> u;};
inline const std::vector<FrozenRejectedIterate> frozen_rejected_iterates{
'''+',\n'.join(rejected)+'\n};\n'
if a.output.exists():assert a.output.read_text()==text
else:a.output.open('x').write(text)
print(m['arm'],len(rows),'original prefix rows; targets',targets)
