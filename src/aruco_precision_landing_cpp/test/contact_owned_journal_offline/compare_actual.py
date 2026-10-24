"""All original251 math/records paired, keeping both real clock traces separate."""
import argparse
import importlib.util
import json
import lzma
from pathlib import Path
import journal_wire as wire

s=importlib.util.spec_from_file_location('journal_paired_literal',Path(__file__).resolve().parent.parent/'contact_batch_observation_offline/reader.py')
paired=importlib.util.module_from_spec(s);s.loader.exec_module(paired)
CLOCKS={'owner_boot':{'pid','completed_ns'},'initialization_step':{'start_ns','completed_ns'},
        'owner_frame':{'scheduled_ns','received_ns','computed_ns'}}


def semantic(record):
    return paired.literal({k:v for k,v in record.items() if k not in CLOCKS.get(record['record'],set())})


def compare(original,actual):
    report={}
    for path in sorted(original.glob('axis*.xz')):
        counts={};n=0
        with lzma.open(path,'rb') as old,lzma.open(actual/path.name,'rb') as new:
            for e in wire.records(new):
                line=old.readline();paired.need(bool(line),'NO_EXTRA_NEW_RECORD');expected=wire.cpj.load_json(line)
                paired.need(semantic(e)==semantic(expected),'ALL_ORIGINAL251_NUMERICAL_RECORDS');n+=1
                counts[e['record']]=counts.get(e['record'],0)+1
            paired.need(not old.read(1),'NO_MISSING_NEW_RECORD')
        paired.need(counts['owner_frame']==251 and counts['worker_summary']==1,'COMPLETE251_SUMMARY')
        report[path.name]=dict(records=n,counts=counts)
    paired.need(len(report)==12,'ALL_TWELVE_OWNERS')
    return dict(pass_all_original251_semantic_records=True,streams=report,
                total_records=sum(v['records'] for v in report.values()),timing_keys_only={k:sorted(v) for k,v in CLOCKS.items()},
                pure_computation_time_keys=paired.KEYS,physical_seconds_and_H_unmasked=True,
                actual_clock_gate_must_be_checked_separately=True,no_new_native_or_GT=True,
                source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('original','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();report=compare(a.original,a.actual)
    with a.output.open('x') as f:json.dump(report,f,indent=2);f.write('\n')
    print(report['total_records'])
