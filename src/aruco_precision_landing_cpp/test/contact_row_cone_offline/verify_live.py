"""Independent Fraction reader; no LP, QR, or native producer imports."""
import argparse
import hashlib
import json
from pathlib import Path
from live_io import verify_live
from wire import frames


def main():
    p = argparse.ArgumentParser()
    for key in ('original', 'input', 'raw', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    p.add_argument('--fixed-lowers', type=Path); a = p.parse_args(); raw = a.raw.read_bytes()
    result = verify_live(json.loads(a.original.read_bytes()), json.loads(a.input.read_bytes()), frames(raw), json.loads(a.fixed_lowers.read_bytes()) if a.fixed_lowers else None)
    result.update(raw_sha256=hashlib.sha256(raw).hexdigest(), input_sha256=hashlib.sha256(a.input.read_bytes()).hexdigest())
    with a.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False); out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('details', 'ranks')}))


if __name__ == '__main__':
    main()
