"""Emit only SHA-frozen original fields for the fifteen first variant requests."""
import argparse
import hashlib
import json
import re
from pathlib import Path

parser = argparse.ArgumentParser(); parser.add_argument('--frozen', type=Path, required=True); parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args(); assert not args.output.exists()
manifest = json.loads((args.frozen.parent/'frozen_manifest.json').read_text())
digests = {row['file']: row['sha256'] for row in manifest['files']}
text = '#pragma once\n#include <array>\n#include <vector>\n#include <string>\n#include <cstdint>\n'
text += 'struct FrozenVariantRequest {std::string stem; int method,scene,cycle; std::uint64_t sequence; double terminal; int variant; std::array<double,10> x; std::array<double,4> previous;};\ninline const std::vector<FrozenVariantRequest> frozen_variant_requests{\n'
paths = sorted(args.frozen.glob('*_request.json')); assert len(paths) == 15
for path in paths:
    assert hashlib.sha256(path.read_bytes()).hexdigest() == digests[path.name]
    m = re.fullmatch(r'method_([567])_scene_([0-4])_tick_(\d+)_attempt_0_request.json', path.name); assert m
    method, scene, cycle = map(int, m.groups()); q = json.loads(path.read_text())['request']
    assert q['known_synthetic'] and q['variant'] == method-4 and q['active_steps'] == 20 and q['request_time_s'] == 1000.+.05*cycle
    text += '{'+json.dumps(path.name.removesuffix('_request.json'))+','+','.join(map(str, [method,scene,cycle,q['request_sequence'],q['fixed_terminal_time_s'],q['variant']]))
    text += ',{'+','.join(map(repr,q['x0']))+'},{'+','.join(map(repr,q['previous_control']))+'}},\n'
text += '};\ninline const std::array<int,15> frozen_first_indices{0,1,2,3,4,5,6,7,8,9,10,11,12,13,14};\n'
args.output.open('x').write(text)
