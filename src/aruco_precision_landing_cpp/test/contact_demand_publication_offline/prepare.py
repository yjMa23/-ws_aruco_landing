"""Bind fixed193 leaves to original model owners using identity metadata only."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

COUNTS = (1, 1, 3, 1, 3, 3)
INPUT_SHA = '407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'


def need(ok, why):
    if not ok:
        raise ValueError(why)


def bind(data, metadata):
    need(data['origin'] == 1009.65 and len(data['axes']) == 6, 'ORIGINAL_CLOCK_AND_AXES')
    models = {}; identities = {}
    for axis, group in enumerate(data['axes']):
        need(group['axis'] == axis and group['observed'] == data['origin'], 'ORDERED_CURRENT_AXES')
        for m in group['models']:
            key = m['key']; need(len(key) == 4, 'ORIGINAL_KEY_SHAPE'); identity = (axis, key[3])
            need(len(key) == 4 and key[:3] == [0, axis, 0] and m['axis'] == axis and type(m['id']) is int and m['id'] >= 0, 'ORIGINAL_LEAF_IDENTITY')
            need(identity not in identities and m['id'] not in models, 'UNIQUE_LEAF_AND_GLOBAL_ID')
            identities[identity] = m['id']; models[m['id']] = identity
    expected = [(axis, owner, count) for axis, count in enumerate(COUNTS) for owner in range(count)]
    need(len(metadata) == 12, 'ALL_ORIGINAL_TWELVE_OWNERS'); by_key = {}
    for v in metadata:
        key = (v['axis'], v['owner_index'], v['owner_count'])
        need(key in expected and key not in by_key, 'EXACT_ORIGINAL_OWNER_KEYS'); by_key[key] = v
    result = []; covered = set()
    for axis, owner, count in expected:
        v = by_key[(axis, owner, count)]; assigned = v['assigned']; population = v['population']
        need(v['origin'] == data['origin'] and v['observed'] == data['origin'] and v['samples'] == 171, 'ORIGINAL_FRAME_193_CLOCK')
        need(all(type(x) is int and x >= 0 for x in assigned+population) and len(set(assigned)) == len(assigned) and len(set(population)) == len(population), 'UNIQUE_ORIGINAL_OWNER_LEAVES')
        need(set(population) == {leaf for a, leaf in identities if a == axis}, 'FULL_ORIGINAL_AXIS_POPULATION')
        need(set(assigned) <= set(population), 'ASSIGNED_SUBSET')
        ids = [identities[(axis, leaf)] for leaf in assigned]
        need(not covered.intersection(ids), 'NO_DUPLICATE_OWNER_LEAF'); covered.update(ids)
        result.append(dict(axis=axis, owner=owner, count=count, original_leaf_ids=assigned, model_ids=ids, population=population))
    need(covered == set(models), 'ALL_CURRENT_MODELS_ASSIGNED_EXACTLY_ONCE')
    return result


def main():
    p = argparse.ArgumentParser(); p.add_argument('--root', type=Path, required=True); p.add_argument('--input', type=Path, required=True); p.add_argument('--output', type=Path, required=True); args = p.parse_args()
    root = args.root.resolve(); raw = args.input.read_bytes(); need(hashlib.sha256(raw).hexdigest() == INPUT_SHA, 'ORIGINAL_FULL_INPUT_SHA')
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'contact_owned_journal_offline'))
    from reader import restored_records
    proof_bytes = (root/'build/contact_lossless_owner_journal_20261024/independent_report.json').read_bytes()
    need(hashlib.sha256(proof_bytes).hexdigest() == '1248b0cceb3688652fd64c4e24d8c2412660224a3c6d6da6502b06fb64017997', 'FROZEN_ORIGINAL_OWNER_REPORT')
    proof = json.loads(proof_bytes); metadata = []; provenance = []
    for axis, count in enumerate(COUNTS):
        for owner in range(count):
            source = root/f'build/contact_lossless_owner_journal_20261024/actual/axis{axis}_owner{owner}.jsonl.xz'
            sha = hashlib.sha256(source.read_bytes()).hexdigest()
            need(sha == proof['raw_sha256'][str((axis, owner, count))], 'ORIGINAL_OWNER_RAW_SHA')
            for event in restored_records(source):
                if event['record'] == 'owner_frame' and event['id'] == 193:
                    # 仅拷贝身份与原时钟；caps/点/λ/基/旧误差界不得进入生产者分区输入。
                    keys = ('axis', 'owner_index', 'owner_count', 'assigned', 'population', 'origin', 'observed', 'samples')
                    metadata.append({k: event['value'][k] for k in keys}); break
            else:
                raise ValueError('MISSING_ORIGINAL_FRAME_193')
            provenance.append(dict(path=str(source), sha256=sha))
    data = json.loads(raw); need(sum(len(a['models']) for a in data['axes']) == 275, 'ALL_275_ORIGINAL_MODELS')
    out = dict(format='original_model_owner_identity_v1', frame=193, origin=data['origin'], input_sha256=INPUT_SHA, owners=bind(data, metadata), provenance=provenance, identity_metadata_only=True, actual_transaction_executed=False)
    with args.output.open('x') as f:
        json.dump(out, f, indent=2, allow_nan=False); f.write('\n')
    print(json.dumps(dict(owners=len(out['owners']), models=sum(len(v['model_ids']) for v in out['owners']), sha256=hashlib.sha256(args.output.read_bytes()).hexdigest())))


if __name__ == '__main__':
    main()
