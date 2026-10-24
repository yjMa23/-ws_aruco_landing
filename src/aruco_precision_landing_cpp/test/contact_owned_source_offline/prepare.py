"""Offline request preparation; the runtime never loads evaluator P/point/dual."""
import argparse
import importlib.util
import json
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('--root', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
s = importlib.util.spec_from_file_location('owned_request_whitelist', a.root/'src/aruco_precision_landing_cpp/test/contact_persistent_direction_query_offline/reader.py')
m = importlib.util.module_from_spec(s)
s.loader.exec_module(m)
source = a.root/'build/contact_row_cone_support_20261024/incremental_actual/input.json'
assert m.paired.old.sha(source) == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f'
a.output.write_text(json.dumps(m.directions(json.loads(source.read_bytes())), separators=(',', ':'), allow_nan=False)+'\n')
