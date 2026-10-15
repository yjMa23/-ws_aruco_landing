"""Generate native DTOs and unmodified default parameters into an empty build dir."""
import argparse, hashlib, importlib.metadata, json, os, subprocess, sys
from pathlib import Path
import yaml

p = argparse.ArgumentParser()
p.add_argument('--px4', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
root = a.px4.resolve()
assert subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD']).decode().strip() == '2ba5840a19ab00f92ce66ee5c09060745d3c6725'
inputs = sorted(set([root/'Tools/msg/px_generate_uorb_topic_files.py', root/'Tools/msg/px_generate_uorb_topic_helper.py', *list((root/'Tools/msg/templates/uorb').glob('*')), *list((root/'src/modules/mc_pos_control').glob('*params.yaml')), *list((root/'src/modules/mc_att_control').glob('*params.yaml')), root/'msg/versioned/TrajectorySetpoint.msg', root/'msg/versioned/VehicleAttitudeSetpoint.msg', root/'msg/VehicleLocalPositionSetpoint.msg']))
input_hashes = {str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs if f.is_file()}
if a.output.exists():
    prior = json.loads((a.output/'generation_manifest.json').read_text())
    assert prior['inputs'] == input_hashes
    assert all(hashlib.sha256((a.output/f).read_bytes()).hexdigest() == sha for f, sha in prior['outputs'].items())
    print('EXISTING_NATIVE_HEADERS_VERIFIED')
    raise SystemExit(0)
a.output.mkdir(parents=True, exist_ok=False)
messages = ['msg/versioned/TrajectorySetpoint.msg', 'msg/versioned/VehicleAttitudeSetpoint.msg', 'msg/VehicleLocalPositionSetpoint.msg']
cmd = [sys.executable, str(root/'Tools/msg/px_generate_uorb_topic_files.py'), '--headers', '-f', *[str(root/s) for s in messages], '-e', str(root/'Tools/msg/templates/uorb'), '-o', str(a.output/'uORB/topics')]
subprocess.run(cmd, check=True, cwd=root, env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
names = set('MPC_XY_P MPC_Z_P MPC_XY_VEL_P_ACC MPC_XY_VEL_I_ACC MPC_XY_VEL_D_ACC MPC_Z_VEL_P_ACC MPC_Z_VEL_I_ACC MPC_Z_VEL_D_ACC MPC_THR_HOVER MPC_THR_MIN MPC_THR_MAX MPC_TILTMAX_AIR MPC_XY_VEL_MAX MPC_Z_VEL_MAX_UP MPC_Z_VEL_MAX_DN MPC_THR_XY_MARG MPC_ACC_DECOUPLE MC_ROLL_P MC_PITCH_P MC_YAW_P MC_YAW_WEIGHT MC_ROLLRATE_MAX MC_PITCHRATE_MAX MC_YAWRATE_MAX'.split())
values = {}
for directory in ['mc_pos_control', 'mc_att_control']:
    for f in sorted((root/'src/modules'/directory).glob('*params.yaml')):
        for group in yaml.safe_load(f.read_text())['parameters']:
            for name, definition in group['definitions'].items():
                if name in names:
                    assert name not in values
                    values[name] = {'default': definition['default'], 'unit': definition.get('unit'), 'source': str(f.relative_to(root)), 'source_sha256': hashlib.sha256(f.read_bytes()).hexdigest()}
assert set(values) == names
with (a.output/'native_default_parameters.hpp').open('x') as f:
    f.write('// Generated from pinned read-only PX4 YAML defaults; not flight runtime parameters.\n#pragma once\nnamespace native_defaults {\n')
    for name, value in sorted(values.items()):
        f.write('inline constexpr float '+name+' = '+str(float(value['default']))+'f;\n')
    f.write('}\n')
with (a.output/'native_default_parameters.json').open('x') as f:
    json.dump({'parameters': values, 'generator_command': cmd, 'versions': {s: importlib.metadata.version(s) for s in ['empy', 'pyros-genmsg', 'PyYAML']}}, f, indent=2)
# Host-only platform definitions; no flight modules or algorithms are substituted.
(a.output/'px4_boardconfig.h').write_text('#pragma once\n#define CONFIG_PLATFORM_POSIX 1\n#define CONFIG_BOARD_ROOT_PATH "."\n')

with (a.output/'generation_manifest.json').open('x') as f:
    json.dump({'inputs': input_hashes, 'outputs': {str(f.relative_to(a.output)): hashlib.sha256(f.read_bytes()).hexdigest() for f in a.output.rglob('*') if f.is_file() and f.name != 'generation_manifest.json'}}, f, indent=2)
