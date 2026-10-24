"""Read-only original refresh DAG counts; no native or numerical solver calls."""
import argparse
import hashlib
import json
from pathlib import Path
from wire import frames
from verify import need


def census(data, records):
    families = []; points = {}; pairs = set(); output = []
    for index, record in enumerate(records[:-1]):
        source = data['groups'][index]; members = source['members']; model = data['models'][members[0]]
        n, m = model['problem']['columns'], len(model['problem']['b'])
        def eligible():
            return [f for f in families if (f['axis'], f['columns'], f['original_rows']) == (source['axis'], n, m)]
        def refresh():
            selected = eligible()
            pairs.update((f['id'], leaf) for f in selected for leaf in members)
            return len(selected)*len(members), sum(points.get(i, 0) for i in members)
        families.extend(f for f in record['families_added'] if f['source_group'] < 0)
        trials, dots = refresh()
        for event in record['visits']:
            families.extend(f for f in record['families_added'] if f['source_group'] == index and f['source_leaf'] == event['leaf'])
            points[event['leaf']] = points.get(event['leaf'], 0)+1
            a, b = refresh(); trials += a; dots += b
        need(trials == record['trials'], 'REFERENCE_REFRESH_TRIALS')
        output.append(dict(group=index, reference_trials=trials, unique_trials=len(eligible())*len(members),
                           reference_point_dots=dots, unique_point_dots=sum(points.get(i, 0) for i in members)))
    summary = records[-1]; need(sum(r['reference_trials'] for r in output) == summary['trials'] and len(pairs) == summary['factorizations'], 'REFERENCE_FACTORS_AND_TRIALS')
    return dict(reference_trials=summary['trials'], unique_trials=sum(x['unique_trials'] for x in output),
                factorizations=len(pairs), reference_point_dots=sum(x['reference_point_dots'] for x in output),
                unique_point_dots=sum(x['unique_point_dots'] for x in output), groups=output, native_LP_QR_calls=0)


def main():
    p = argparse.ArgumentParser()
    for name in ('input', 'raw', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    a = p.parse_args(); inputs, raw = a.input.read_bytes(), a.raw.read_bytes(); result = census(json.loads(inputs), frames(raw))
    result.update(input_sha256=hashlib.sha256(inputs).hexdigest(), raw_sha256=hashlib.sha256(raw).hexdigest())
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'groups'}))


if __name__ == '__main__':
    main()
