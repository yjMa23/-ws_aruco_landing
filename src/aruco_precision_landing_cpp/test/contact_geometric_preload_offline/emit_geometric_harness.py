"""只改新生成物的请求和policy证据；旧生成器/common源只读。"""
from pathlib import Path
import hashlib,json,subprocess,sys
here=Path(__file__).resolve().parent;out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
subprocess.run([sys.executable,str(here.parent/'contact_physical_contact_offline/emit_physical_harness.py'),str(out)],check=True)
p=out/'physical_contact_test.cpp';raw=p.read_bytes();s=raw.decode();patches=[]
def replace(before,after):
 global s
 assert s.count(before)==1,before;s=s.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include "physical_contact_contract.hpp"','#include "physical_contact_contract.hpp"\n#include "geometric_preload_request.hpp"')
replace('c.epoch,cache,old,cache_time,adopted,physical_contact::frequency_radps);','c.epoch,cache,old,cache_time,adopted,physical_contact::frequency_radps,true);')
replace('bool contact_continuation=false;int continuation_commands=0;','bool contact_continuation=false;int continuation_commands=0;bool preload_latched=false;')
replace('actual_contact::normal_feedback_request(x,omega,deck,c.model,physical_contact::frequency_radps);','geometric_preload::request(x,omega,deck,c.model,owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL,&preload_latched);')
replace('<< ",\\"confirmed\\":" << confirmed << ",\\"measured\\":";','<< ",\\"confirmed\\":" << confirmed << ",\\"preload_latched\\":" << preload_latched << ",\\"measured\\":";')
replace('TEST(PhysicalContactContinuation, StaticPostcapturePhysicalContact)','TEST(GeometricPreloadContinuation, StaticFullActualCommandsAndPreload)')
(out/'geometric_preload_test.cpp').write_text(s)
(out/'geometric_harness_generation.json').write_text(json.dumps(dict(parent_generated_sha256=hashlib.sha256(raw).hexdigest(),geometric_generated_sha256=hashlib.sha256(s.encode()).hexdigest(),patches=patches,original_common_and_parent_generators_unchanged=True,legacy_finish_assertion_unchanged=True),indent=2)+'\n')
# Frozen original actual input, never a replacement mission or new search result.
fixture=json.loads(Path(sys.argv[2]).read_text());event=fixture['event'];header=['#pragma once','#include <array>','namespace frozen_near_contact {']
for key,values in [('state',event['measured']),('previous',event['previous']),('old_requested',event['requested']),('physical',fixture['physical']),('deck_p',event['deck_p']),('deck_q',event['deck_q'])]:
 header.append('constexpr std::array<double,'+str(len(values))+'> '+key+'={'+','.join(format(float(v),'.17g')for v in values)+'};')
header.append('}');(out/'frozen_near_contact.hpp').write_text('\n'.join(header)+'\n')
