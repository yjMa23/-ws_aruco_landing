"""Independent actual tick coverage and wall-time audit; no controller/solver/plant calls."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics


def percentile(values, fraction):
    if not values:
        return None
    values = sorted(values)
    index = (len(values) - 1) * fraction
    left = int(index)
    return values[left] + (values[min(left + 1, len(values) - 1)] - values[left]) * (index - left)


def audit(summary, events):
    periods = [e for e in events if e['kind'] == 'CONTROL_PERIOD']
    expected = min(600, int(math.floor((summary['end_time'] - 1000) / .05 + 1e-8)) + 1)
    times = [1000 + .05 * k for k in range(expected)]
    actual = [e['time'] for e in periods]
    assert len(actual) == expected and all(abs(a - b) <= 1e-10 for a, b in zip(actual, times)), (actual[-3:], times[-3:])
    elapsed = [e['elapsed'] for e in periods]
    assert all(math.isfinite(t) and t >= 0 for t in elapsed)
    if summary['stop'] == 'RECOVERED_NO_TOUCHDOWN':
        assert abs(actual[-1] - summary['end_time']) <= 1e-10
    return {'count': len(elapsed), 'mean_s': statistics.fmean(elapsed), 'p95_s': percentile(elapsed, .95),
            'p99_s': percentile(elapsed, .99), 'max_s': max(elapsed), 'miss_50ms': sum(t > .05 for t in elapsed),
            'last_controller_time_s': actual[-1], 'physical_end_time_s': summary['end_time']}, elapsed


def self_test():
    summary = {'end_time': 1000.1, 'stop': 'RECOVERED_NO_TOUCHDOWN'}
    events = [{'kind': 'CONTROL_PERIOD', 'time': 1000 + .05 * k, 'elapsed': .001} for k in range(3)]
    assert audit(summary, events)[0]['count'] == 3
    for bad in [events[:-1], events + [events[-1]], [events[0], events[2], events[1]]]:
        try:
            audit(summary, bad)
        except AssertionError:
            continue
        raise AssertionError('missing, duplicate, or reordered period accepted')
    events[-1]['elapsed'] = .051
    assert audit(summary, events)[0]['miss_50ms'] == 1
    assert percentile([1, 2, 3], .95) == 2.9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--build', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        print(json.dumps({'self_test': 'PASS', 'negative_checks': 3, 'deadline_miss_preserved': True}))
        return
    assert args.build and args.output
    cases = args.build / 'cases'
    rows, failures, all_elapsed, hashes = [], [], [], {}
    for method in range(8):
        for scene in range(6):
            stem = f'method_{method}_scene_{scene}'
            summary_path, events_path = cases / f'{stem}_summary.json', cases / f'{stem}_events.jsonl'
            try:
                summary = json.loads(summary_path.read_text())
                events = [json.loads(line) for line in events_path.read_text().splitlines()]
                assert summary['method'] == method and summary['scene'] == scene
                assert not summary['actual_touchdown'] and summary['landing_success'] is None and summary['real_H_s'] == 0
                stats, elapsed = audit(summary, events)
                rows.append({'method': method, 'scene': scene, 'stop': summary['stop'], **stats})
                all_elapsed.extend(elapsed)
                for path in (summary_path, events_path):
                    hashes[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
            except (AssertionError, ValueError, KeyError, OSError) as error:
                failures.append({'method': method, 'scene': scene, 'error': repr(error)})
    result = {'pass': not failures and len(rows) == 48 and not any(t > .05 for t in all_elapsed),
              'coverage_pass': not failures and len(rows) == 48, 'errors': failures, 'episodes': rows,
              'count': len(all_elapsed), 'mean_s': statistics.fmean(all_elapsed) if all_elapsed else None,
              'p95_s': percentile(all_elapsed, .95), 'p99_s': percentile(all_elapsed, .99),
              'max_s': max(all_elapsed, default=0), 'miss_50ms': sum(t > .05 for t in all_elapsed),
              'file_sha256': hashes, 'old_missing_times_reconstructed': False,
              'wcet_qualified': False, 'new_heldout_inputs': False, 'goal_achieved': False}
    with args.output.open('x') as f:
        json.dump(result, f, indent=2)
        f.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('episodes', 'file_sha256')}))
    raise SystemExit(0 if result['pass'] else 1)


if __name__ == '__main__':
    main()
