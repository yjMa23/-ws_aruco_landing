"""Restore new wire, then run original complete-P/exact-certificate/clock audit."""
import argparse
import importlib.util
import json
import lzma
from pathlib import Path
import journal_wire as wire

s=importlib.util.spec_from_file_location('journal_original_owner_reader',Path(__file__).resolve().parent.parent/'contact_owned_source_offline/reader.py')
old=importlib.util.module_from_spec(s);s.loader.exec_module(old)
original_records=old.records


def restored_records(path):
    if path.name.startswith('axis'):
        with lzma.open(path,'rb') as f:
            yield from wire.records(f)
    else:yield from original_records(path)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();old.records=restored_records
    setup=json.loads((a.actual/'setup.json').read_bytes());assert setup['wire_format']=='CPJCB001_OWNER_CAPS_RLE'
    report=old.verify(a.root.resolve(),a.actual.resolve())
    with a.output.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('owner_costs','raw_sha256')}))
