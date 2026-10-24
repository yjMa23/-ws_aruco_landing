"""Strict original mathematical/decision identity, preserving float64 bit patterns."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
from wire import frames
from verify import need

OMIT = {'math_ms', 'elapsed_before_summary_ms', 'trials', 'negative_rejections', 'numeric_rejections',
        'trial_reuses', 'point_dot_calls', 'point_reuses', 'proof_certifications'}


def canonical(value):
    if type(value) is dict:
        return ('dict', tuple((k, canonical(v)) for k, v in sorted(value.items()) if k not in OMIT))
    if type(value) is list:
        return ('list', tuple(map(canonical, value)))
    if type(value) is float:
        return ('float64', struct.pack('>d', value).hex())
    return (type(value).__name__, value)


def compare(reference, candidate, census):
    need(len(reference) == len(candidate) == len(census['groups'])+1, 'ALL_ORIGINAL_RECORDS')
    for index, (old, new) in enumerate(zip(reference, candidate)):
        need(canonical(old) == canonical(new), 'BIT_IDENTITY_RECORD_'+str(index))
    for old, new, c in zip(reference, candidate, census['groups']):
        need(new['trials'] == c['unique_trials'] and new['trials']+new['trial_reuses'] == old['trials'], 'EXACT_TRIAL_DAG')
        need(new['point_dot_calls'] == c['unique_point_dots'] and new['point_dot_calls']+new['point_reuses'] == c['reference_point_dots'], 'EXACT_POINT_DAG')
    for key in ('trial_reuses', 'point_dot_calls', 'point_reuses', 'proof_certifications'):
        need(type(candidate[-1][key]) is int and candidate[-1][key] == sum(x[key] for x in candidate[:-1]), 'PERFORMANCE_COUNTER_SUM')
    return dict(pass_bit_identity=True, records=len(reference), all_mathematical_types_and_float_bits_identical=True,
                visits=candidate[-1]['visits'], factorizations=candidate[-1]['factorizations'], unique_trials=candidate[-1]['trials'],
                trial_reuses=candidate[-1]['trial_reuses'], unique_point_dots=candidate[-1]['point_dot_calls'],
                point_reuses=candidate[-1]['point_reuses'], source_gate_pass=False)


def main():
    p = argparse.ArgumentParser()
    for name in ('reference', 'candidate', 'census', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    a = p.parse_args(); old, new = a.reference.read_bytes(), a.candidate.read_bytes()
    report = compare(frames(old), frames(new), json.loads(a.census.read_bytes()))
    report.update(reference_sha256=hashlib.sha256(old).hexdigest(), candidate_sha256=hashlib.sha256(new).hexdigest())
    with a.output.open('x') as out:
        json.dump(report, out, indent=2); out.write('\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
