"""Independently check every reconstructed physical row, including unused rows."""
import argparse
from collections import defaultdict
import hashlib
import json
import lzma
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'contact_persistent_forest_offline'))
import verify_stream as physical


def verify(models_path, frames_path):
    frames = json.loads(frames_path.read_text())
    assert len(frames) == 194 and frames[-1]['id'] == 193
    history, generations = physical.histories(frames)
    counts, seen, by_axis = defaultdict(int), set(), defaultdict(int)
    with lzma.open(models_path, 'rt') as source:
        for line in source:
            model = json.loads(line)
            if model['record'] != 'model':
                continue
            ep, axis, generation, leaf = model['key']
            assert tuple(model['key']) not in seen
            seen.add(tuple(model['key']))
            assert generation == generations[193][axis] and model['frame_id'] == 193
            p, spec = model['problem'], model['spec']
            n, N, initial = p['columns'], model['samples'], model['initial_samples']
            assert len(p['a']) == len(p['b'])*n and n == len(spec['scale'])
            assert n in (2, 7) and N == 171 and initial == 93
            assert len(p['b']) == (12 if spec['harmonic'] else 0)+2*N+len(model['extra_b'])+2*n
            context = dict(spec=spec, cap=spec['amplitude'], init=initial,
                           m0=model['initial_rows'], extra_a=model['extra_a'], extra_b=model['extra_b'],
                           row_caps=model['row_caps'], pool={}, cache={}, active=True,
                           versioned_rhs=True, rhs_revision=model['rhs_revision'], pool_revision={},
                           pending_rhs=False, product_expected=spec['harmonic'],
                           product_start=model.get('product_start'), product_bounds=model.get('product_bounds'))
            event = dict(episode=ep, axis=axis, leaf=leaf, spec=spec, samples=N,
                         initial_rows=model['initial_rows'], row_caps=model['row_caps'],
                         extra_a=model['extra_a'], extra_b=model['extra_b'],
                         rhs_revision=model['rhs_revision'], product_bounds=model.get('product_bounds'),
                         row_pool=[dict(id=i, a=p['a'][i*n:(i+1)*n], b=b) for i, b in enumerate(p['b'])])
            physical.check_pool(event, context, history[(ep, axis, generation)], counts)
            by_axis[axis] += 1
            counts['complete_models'] += 1
    assert dict(by_axis) == {0: 1, 1: 1, 2: 94, 3: 1, 4: 89, 5: 89}
    return dict(pass_complete_physical_rows=True, counts=dict(counts), by_axis=dict(by_axis),
                includes_unconsumed_rows=True, sampling_not_used_for_containment=True,
                published_rows_bitwise_replay_is_separate=True,
                H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--models', type=Path, required=True)
    parser.add_argument('--frames', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    started = time.monotonic()
    result = verify(args.models, args.frames)
    result['wall_s'] = time.monotonic()-started
    result['inputs_sha256'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in [args.models, args.frames]}
    physical.save(args.output, result)
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
