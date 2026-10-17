"""只导出原三失败周期的数值格式测试语料，不改变controller输入或执行顺序。"""
from pathlib import Path
import json,sys,math
out=Path(sys.argv[1]);data=json.loads(Path(sys.argv[2]).read_text());values=[]
def visit(x):
 if isinstance(x,dict):
  for v in x.values():visit(v)
 elif isinstance(x,list):
  for v in x:visit(v)
 elif type(x)is float:
  assert math.isfinite(x);values.append(x)
visit(data['failed_periods']);values=sorted(set(values));out.mkdir(parents=True,exist_ok=True)
(out/'frozen_format_values.hpp').write_text('#pragma once\n#include <vector>\ninline std::vector<double> frozen_format_values(){return {'+','.join(v.hex()for v in values)+'};}\n')
(out/'formatter_fixture_manifest.json').write_text(json.dumps(dict(original_failed_periods=[v['cycle']for v in data['failed_periods']],finite_format_values=len(values),only_formatter_test_corpus=True,original_full_controller_inputs_unchanged=True),indent=2)+'\n')
