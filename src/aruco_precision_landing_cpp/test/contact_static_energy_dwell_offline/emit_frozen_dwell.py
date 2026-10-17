"""将已封存实际输入只读导出为普通C++测试头，不改轨迹或选择新时间段。"""
import json,sys
from pathlib import Path
out=Path(sys.argv[1]);frozen=json.loads(Path(sys.argv[2]).read_text());out.mkdir(parents=True,exist_ok=True)
array=lambda x:'{{'+','.join(repr(float(v))for v in x)+'}}'
lines=['#pragma once','#include "static_energy_dwell.hpp"','namespace aruco_precision_landing_cpp::static_energy_dwell {','struct FrozenCase {const char * name;int expected;Input input;};','inline std::vector<FrozenCase> all_frozen_cases(){std::vector<FrozenCase> cases;']
for c in frozen['cases']:
 lines+=['{Input in;',f'in.state={array(c["state"])};',f'in.physical={array(c["physical"])};',f'in.contact={array(c["contact"])};',f'in.deck_origin={array(c["motion"]["origin"])};',f'in.motion_mode={c["motion"]["mode"]};',f'in.begin={c["begin"]!r};in.end={c["end"]!r};in.capture={c["capture"]!r};in.state_radius={c["state_radius"]!r};in.time_radius={c["time_radius"]!r};']
 for h in c['holds']:lines+=[f'in.holds.push_back({{{h["begin"]!r},{h["end"]!r},{array(h["control"])}}});']
 expected=-1 if c['expected']is None else int(c['expected'])
 lines+=[f'in.contacted={str(bool(c["frozen_original_tail"][0]["pre_contacted"])).lower()};']
 lines+=[f'cases.push_back({{{json.dumps(c["name"])},{expected},in}});}}']
lines+=['return cases;}','}'];(out/'frozen_energy_dwell.hpp').write_text('\n'.join(lines)+'\n')
