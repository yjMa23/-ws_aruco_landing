"""Derive the real-discovery input without any prepaid oracle or point."""
import argparse
import hashlib
import json
from pathlib import Path
from live_io import live_input
from verify import need


def main():
    p = argparse.ArgumentParser(); p.add_argument('--original', type=Path, required=True); p.add_argument('--output', type=Path, required=True); a = p.parse_args()
    raw = a.original.read_bytes(); need(hashlib.sha256(raw).hexdigest() == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f', 'ORIGINAL_670_IDENTITY')
    data = live_input(json.loads(raw))
    with a.output.open('x') as out:
        json.dump(data, out, separators=(',', ':'), allow_nan=False); out.write('\n')
    print(json.dumps(dict(original_sha256=hashlib.sha256(raw).hexdigest(), input_sha256=hashlib.sha256(a.output.read_bytes()).hexdigest(), groups=len(data['groups']), obligations=sum(len(g['queries']) for g in data['groups']), prepaid_oracle_fields_removed=True)))


if __name__ == '__main__':
    main()
