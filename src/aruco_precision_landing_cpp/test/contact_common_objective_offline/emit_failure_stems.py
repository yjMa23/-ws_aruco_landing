"""Select the original20 by actual frozen rejection evidence, never by scene membership."""
from pathlib import Path
import argparse,hashlib,json
p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();rows=[]
reasons={'candidate terminal margin violates scaled hard constraint':18,'candidate violates reserved constraint lower bounds':2}
for path in sorted(a.frozen.glob('method_7_scene_*_result.json')):
 result=json.loads(path.read_text())
 if result['raw']!=0 or result['failure_reason'] not in reasons:continue
 request=path.with_name(path.name.replace('_result','_request'));q=json.loads(request.read_text())['request'];assert q['variant']==3
 rows.append(dict(stem=path.name.removesuffix('_result.json'),reason=result['failure_reason'],request_sha256=hashlib.sha256(request.read_bytes()).hexdigest(),original_result_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
assert len(rows)==20 and all(sum(x['reason']==r for x in rows)==n for r,n in reasons.items())
text='#pragma once\n#include <array>\n#include <string>\ninline const std::array<std::string,20> kOriginalFailureStems = {{'+','.join(json.dumps(x['stem']) for x in rows)+'}};\n';a.output.write_text(text);a.output.with_suffix('.json').write_text(json.dumps(dict(original_failure_count=20,rows=rows),indent=2)+'\n')
