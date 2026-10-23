"""Copy every frozen binary64 bound; this does not fit or rescale a model."""
import argparse
import hashlib
import json
from pathlib import Path

p=argparse.ArgumentParser();p.add_argument('--artifact',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
expected='da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a'
assert hashlib.sha256(a.artifact.read_bytes()).hexdigest()==expected
v=json.loads(a.artifact.read_text());b=v['global_bounds'];assert len(b)==201 and all(len(row)==4 for row in b)
text='// Generated from the exact frozen artifact; do not edit or rescale.\n#pragma once\n#include <array>\nnamespace aruco_precision_landing_cpp::process_noise_envelope\n{\n'
text+='inline constexpr const char * kArtifactSha = "'+expected+'";\n'
text+='inline constexpr std::array<observed_prediction_offline::Bounds, 201> kBounds{{\n'
text+=''.join('  {'+', '.join(format(x,'.17g')for x in row)+'},\n'for row in b)+'}};\n}\n'
with a.output.open('x')as out:out.write(text)
print(expected,len(b)*4,'unchanged binary64 bounds')
