"""保持原common和生成器；新法向QP只替换确认后的请求并逐调用记录。"""
from pathlib import Path
import hashlib,json,subprocess,sys
here=Path(__file__).resolve().parent;out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True);frozen=json.loads(Path(sys.argv[2]).read_text())
subprocess.run([sys.executable,str(here.parent/'contact_physical_contact_offline/emit_physical_harness.py'),str(out)],check=True)
p=out/'physical_contact_test.cpp';raw=p.read_bytes();s=raw.decode();patches=[]
def replace(before,after):
 global s
 assert s.count(before)==1,before;s=s.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include "physical_contact_contract.hpp"','#include "physical_contact_contract.hpp"\n#include "normal_slew_mpc.hpp"')
replace('c.epoch,cache,old,cache_time,adopted,physical_contact::frequency_radps);','c.epoch,cache,old,cache_time,adopted,physical_contact::frequency_radps,false,true);')
replace('bool contact_continuation=false;int continuation_commands=0;','bool contact_continuation=false;int continuation_commands=0;normal_slew::Controller normal_mpc;')
replace('const auto requested=actual_contact::normal_feedback_request(x,omega,deck,c.model,physical_contact::frequency_radps);','const auto requested=normal_mpc.request(x,omega,deck,c.model,cache,time,*capture_deadline,hold,owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL);\n    normal_slew::write_evidence(events,normal_mpc.evidence());')
replace('TEST(PhysicalContactContinuation, StaticPostcapturePhysicalContact)','TEST(NormalSlewMpcContinuation, StaticFullActualCommandsWithImpactSpeed)')
(out/'normal_slew_test.cpp').write_text(s);(out/'normal_harness_generation.json').write_text(json.dumps(dict(parent_generated_sha256=hashlib.sha256(raw).hexdigest(),generated_sha256=hashlib.sha256(s.encode()).hexdigest(),patches=patches,legacy_finish_assertion_unchanged=True,original_generators_unchanged=True),indent=2)+'\n')
header=['#pragma once','#include <array>','namespace frozen_normal_ack {'];event=frozen['ack']
for key,values in [('state',event['measured']),('previous',event['previous']),('physical',frozen['inputs']['geometric_actual']['physical']),('deck_p',event['deck_p']),('deck_q',event['deck_q'])]:header.append('constexpr std::array<double,'+str(len(values))+'> '+key+'={'+','.join(format(float(v),'.17g')for v in values)+'};')
for key,value in [('time',event['time']),('hold',event['hold_s']),('capture',1014.55)]:header.append('constexpr double '+key+'='+format(value,'.17g')+';')
header.append('}');(out/'frozen_normal_ack.hpp').write_text('\n'.join(header)+'\n')
# Exact old input strings remain a byte-level metadata regression, not new mission inputs.
text=['#pragma once','namespace frozen_normal_inputs {']
for i,name in enumerate(['legacy_actual','parent_actual','geometric_actual']):text.append('constexpr const char * expected_'+str(i)+'=R"OLDINPUT('+frozen['input_texts'][name]+')OLDINPUT";')
text.append('}');(out/'frozen_normal_inputs.hpp').write_text('\n'.join(text)+'\n')

# Same actual failed interval, not a regenerated mission or a target shift.
boundary=json.loads((here/'frozen_contact_boundary_failure.json').read_text());row=boundary['failure'];data=boundary['contact_input']
header=['#pragma once','#include <array>','namespace frozen_contact_boundary {']
for key,values in [('state',row['x']),('control',row['u']),('previous',row['old']),('physical',data['physical']),('contact',data['contact']),('origin',data['motion']['origin']),('translation',data['motion']['translation']),('heave',data['motion']['heave']),('roll',data['motion']['roll']),('pitch',data['motion']['pitch'])]:
 header.append('constexpr std::array<double,'+str(len(values))+'> '+key+'={'+','.join(format(float(v),'.17g')for v in values)+'};')
for key,value in [('time',row['a']-data['time_origin']),('dt',row['b']-row['a'])]:header.append('constexpr double '+key+'='+format(value,'.17g')+';')
header.append('}');(out/'frozen_contact_boundary.hpp').write_text('\n'.join(header)+'\n')
# Constructor-only byte regression for all three protected old policy inputs.
data=frozen['inputs']['legacy_actual'];extra=['namespace frozen_trace_initial {']
for key,values in [('state',data['initial']),('control',data['initial_control']),('previous',data['initial_previous']),('origin',data['motion']['origin']),('translation',data['motion']['translation']),('heave',data['motion']['heave']),('roll',data['motion']['roll']),('pitch',data['motion']['pitch'])]:
 extra.append('constexpr std::array<double,'+str(len(values))+'> '+key+'={'+','.join(format(float(v),'.17g')for v in values)+'};')
extra.append('constexpr double cache_time='+format(data['initial_cache_time'],'.17g')+';')
extra.append('constexpr unsigned long long epoch='+str(data['epoch'])+'ULL,adoption='+str(data['initial_adoption'])+'ULL;');extra.append('}')
with(out/'frozen_normal_inputs.hpp').open('a')as f:f.write('\n'.join(extra)+'\n')
