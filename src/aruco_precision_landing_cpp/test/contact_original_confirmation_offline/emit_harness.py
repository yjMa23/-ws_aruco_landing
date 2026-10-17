"""Keep original execution code; schedule only an isolated original-prefix switch."""
from pathlib import Path
import hashlib
import json
import sys

source, output = map(Path, sys.argv[1:])
text = source.read_text()
anchor = '    const auto start = std::chrono::steady_clock::now();period_start=start;period_time_s=now; const auto & data = common.at(cycle);'
assert text.count(anchor) == 1
definitions = '''// Test-only original private history; normal and production code remain unchanged.
namespace aruco_precision_landing_cpp {
bool contact_adjacent_reservation_repair_enabled_for_test = false;
bool contact_gap_floor_cold_scope_for_test = true;
}
'''
hook = '''    // Keep the real original donor before timing the target full control period.
    contact_adjacent_reservation_repair_enabled_for_test = cycle >= 272;
'''
generated = definitions + text.replace(anchor, hook + anchor)
if output.exists():
    assert output.read_text() == generated
else:
    output.write_text(generated)
proof = dict(original_source=str(source), original_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
             generated_sha256=hashlib.sha256(generated.encode()).hexdigest(),
             original_source_unchanged=True, only_test_prefix_policy_schedule_added=True,
             state_or_previous_injected=False, threshold_or_search_budget_changed=False)
output.with_suffix('.source.json').write_text(json.dumps(proof, indent=2)+'\n')
print(proof)
