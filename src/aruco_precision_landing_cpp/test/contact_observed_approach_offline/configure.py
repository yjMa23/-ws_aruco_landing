"""Reuse the registered dependency options in a fresh test-only build."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--previous-config',type=Path,required=True);p.add_argument('--build',type=Path,required=True);a=p.parse_args()
assert not a.build.exists()
old=json.loads(a.previous_config.read_text())['command'];options=[v for v in old if v.startswith('-D')]
cmd=['cmake','-S',str(Path(__file__).resolve().parent),'-B',str(a.build),*options,'-DOBSERVED_RUNTIME_DIR='+str(a.build/'runtime'),'-DCONTACT_COMMON_CONTINUE_AFTER_RECOVERY=OFF']
print(json.dumps({'command':cmd}),flush=True);raise SystemExit(subprocess.call(cmd))
