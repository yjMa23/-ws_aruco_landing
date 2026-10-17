"""Emit original request fields after verifying the restored archive member manifest."""
import argparse
import hashlib
import json
import re
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--frozen', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
manifest = json.loads((args.frozen.parent.parent/(args.frozen.name+'_restored_manifest.json')).read_text())
digests = {row['file']: row['sha256'] for row in manifest['files']}
rows = []
for path in args.frozen.glob('*_request.json'):
    assert hashlib.sha256(path.read_bytes()).hexdigest() == digests[path.name]
    match = re.fullmatch(r'method_([567])_scene_([0-4])_tick_(\d+)_attempt_(\d+)_request.json', path.name)
    assert match, path
    method, scene, cycle, _ = map(int, match.groups())
    q = json.loads(path.read_text())['request']
    assert q['known_synthetic'] and q['variant'] == method-4
    assert q['request_time_s'] == 1000.+.05*cycle and 1 <= q['active_steps'] <= 20
    rows.append((method, scene, q['request_sequence'], cycle, path.stem.removesuffix('_request'), q))
rows.sort()
assert rows
header = '#pragma once\n#include <array>\n#include <vector>\n#include <string>\n#include <cstdint>\n'
header += 'struct FrozenVariantRequest {std::string stem; int method,scene,cycle; std::uint64_t sequence; double terminal; int variant; std::array<double,10> x; std::array<double,4> previous;};\ninline const std::vector<FrozenVariantRequest> frozen_variant_requests{\n'
for method, scene, sequence, cycle, stem, q in rows:
    header += '{'+json.dumps(stem)+','+','.join(map(str, [method, scene, cycle, sequence, q['fixed_terminal_time_s'], q['variant']]))
    header += ',{'+','.join(map(repr, q['x0']))+'},{'+','.join(map(repr, q['previous_control']))+'}},\n'
# The included variant fixture registers unused tests; only FrozenActualHistory runs here.
header += '};\ninline const std::array<int,15> frozen_first_indices{};\n'
if args.output.exists():
    assert args.output.read_text() == header
else:
    args.output.open('x').write(header)
print('original ordered requests', len(rows))
