#!/usr/bin/env python3
"""Reuse pinned dependency paths from a recorded configure, in an isolated new build."""
import argparse
import json
import subprocess
from pathlib import Path

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--prior-config',type=Path,required=True);parser.add_argument('--build',type=Path,required=True)
parser.add_argument('--runtime',type=Path,required=True);args=parser.parse_args()
old=json.loads(args.prior_config.read_text())['command'];assert old[0]=='cmake'
options=[x for x in old if x.startswith('-D') and not x.startswith('-DCONTACT_COMMON_CONTINUE_AFTER_RECOVERY=')]
command=['cmake','-S',str(Path(__file__).resolve().parent),'-B',str(args.build),
         *options,'-DOBSERVED_RUNTIME_DIR='+str(args.runtime),'-DCONTACT_COMMON_CONTINUE_AFTER_RECOVERY=OFF']
print(json.dumps({'command':command},ensure_ascii=False),flush=True)
raise SystemExit(subprocess.run(command).returncode)
