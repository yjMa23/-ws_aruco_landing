"""在原实际生成物上唯一替换已预登记频率；原common/实际生成器不写。"""
from pathlib import Path
import hashlib,json,subprocess,sys
here=Path(__file__).resolve().parent;out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
subprocess.run([sys.executable,str(here.parent/'contact_actual_contact_offline/emit_harness.py'),str(out)],check=True)
p=out/'actual_contact_test.cpp';raw=p.read_bytes();s=raw.decode();patches=[]
def replace(before,after):
 global s
 assert s.count(before)==1,before;s=s.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include "contact_continuation.hpp"','#include "contact_continuation.hpp"\n#include "physical_contact_contract.hpp"')
replace('c.epoch,cache,old,cache_time,adopted);','c.epoch,cache,old,cache_time,adopted,physical_contact::frequency_radps);')
replace('normal_feedback_request(x,omega,deck,c.model);','normal_feedback_request(x,omega,deck,c.model,physical_contact::frequency_radps);')
replace('TEST(ActualContactContinuation, StaticFullActualCommandsDrivePhysicalContact)','TEST(PhysicalContactContinuation, StaticPostcapturePhysicalContact)')
# 保留原finish/旧窗口GTest FAIL，不把新物理窗口事后写回原接受门。
q=out/'physical_contact_test.cpp';q.write_text(s)
(out/'physical_harness_generation.json').write_text(json.dumps(dict(original_generated_sha256=hashlib.sha256(raw).hexdigest(),physical_generated_sha256=hashlib.sha256(s.encode()).hexdigest(),patches=patches,legacy_finish_assertion_unchanged=True),indent=2)+'\n')
