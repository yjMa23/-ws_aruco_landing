"""Independent scheduling checks; actual dynamics remain checked by the common reader."""
import argparse
import collections
import copy
import json
from pathlib import Path


def check(plan, record, endpoints, previous, previous_offered, offset):
    assert record['time'] == plan['time'] and record['budget'] == 2 and record['offset'] == offset
    assert len(record['endpoints']) == len(endpoints) == 20
    times = [item['time'] for item in record['endpoints']]
    assert max(abs(a-b) for a, b in zip(times, endpoints)) <= 1e-10
    assert plan['offered_times'] == times and len(set(times)) == 20
    assert record['expired_previous'] == [t for t in previous_offered if t <= plan['time']]
    tried = record['attempted_times']
    assert len(tried) == len(set(tried)) == plan['attempts'] and len(tried) <= 2
    ordered = list(reversed(times))
    ordered = ordered[offset:]+ordered[:offset]
    if previous is not None and previous['state'] == 1:
        ordered = [previous['selected_time']]
    elif previous is not None and previous['selected_time'] in ordered:
        pending = previous['selected_time']; ordered.remove(pending); ordered.insert(0, pending)
    assert tried == ordered[:len(tried)]
    for item in record['endpoints']:
        expected = 'TRIED' if item['time'] in tried else 'UNTRIED'
        assert item['classification'] == expected
        if expected == 'TRIED':
            assert item['status'] in range(6) and isinstance(item['reason'], str)
            assert type(item['solver']) in (bool, int) and item['solver'] in (0, 1)
            # 原Bound成功结果允许空reason；失败仍须明确原因，成功须有实际solver记录。
            assert item['solver'] if item['status'] == 5 else bool(item['reason'])
        else:
            assert item['status'] is None and item['reason'] == 'UNTRIED' and not item['solver']
    return (list(reversed(times)).index(tried[-1])+1)%20 if tried else offset


def self_test():
    times = [1000.+j*.05 for j in range(1, 21)]
    plan = dict(time=1000., state=0, selected_time=None, offered_times=times, attempts=2)
    record = dict(time=1000., budget=2, offset=0, attempted_times=list(reversed(times))[:2], expired_previous=[],
                  endpoints=[dict(time=t, classification='TRIED' if t in times[-2:] else 'UNTRIED',
                                  status=2 if t in times[-2:] else None, reason='excluded' if t in times[-2:] else 'UNTRIED', solver=False) for t in times])
    assert check(plan, record, times, None, [], 0) == 2
    positive = copy.deepcopy(record); positive['endpoints'][-1].update(status=5, reason='', solver=True)
    assert check(plan, positive, times, None, [], 0) == 2
    for fault in ('missing_endpoint', 'offset', 'expiry', 'over_budget', 'classification', 'solver_flag'):
        p, r = copy.deepcopy(plan), copy.deepcopy(record)
        if fault == 'missing_endpoint': r['endpoints'].pop()
        if fault == 'offset': r['offset'] = 1
        if fault == 'expiry': r['expired_previous'] = [1000.]
        if fault == 'over_budget': r['attempted_times'].append(times[-3]); p['attempts'] = 3
        if fault == 'classification': r['endpoints'][0]['classification'] = 'TRIED'
        if fault == 'solver_flag': r['endpoints'][-1]['solver'] = 2
        try:
            check(p, r, times, None, [], 0)
        except AssertionError:
            continue
        raise AssertionError('undetected scheduling corruption: '+fault)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--cases', type=Path); parser.add_argument('--output', type=Path)
    parser.add_argument('--self-test', action='store_true'); args = parser.parse_args(); self_test()
    if args.self_test: print('6 scheduling corruptions rejected'); return
    assert args.cases and args.output and not args.output.exists()
    counts = collections.Counter(); episodes = []
    for path in sorted(args.cases.glob('method_*_events.jsonl')):
        events = [json.loads(line) for line in path.open()]; plans = [e for e in events if e['kind'] == 'PLAN']
        accounting = [e for e in events if e['kind'] == 'SEARCH_ACCOUNTING']; assert len(accounting) == len(plans)
        previous = None; offered = []; offset = 0; scene = int(path.name.split('_')[3])
        for plan, record in zip(plans, accounting):
            packet = json.loads((args.cases/f"common_scene_{scene}_tick_{plan['cycle']}.json").read_text())
            endpoints = [row[0] for row in packet['points'][::10]][1:]
            offset = check(plan, record, endpoints, previous, offered, offset)
            counts.update(item['classification'] for item in record['endpoints'])
            counts['expired_previous'] += len(record['expired_previous']); counts['planning_calls'] += 1
            for ordinal, t in enumerate(record['attempted_times']):
                request = path.with_name(path.name.replace('_events.jsonl', f"_tick_{plan['cycle']}_attempt_{ordinal}_request.json"))
                item = next(item for item in record['endpoints'] if item['time'] == t)
                assert request.exists() == item['solver']
                if request.exists(): assert json.loads(request.read_text())['request']['fixed_terminal_time_s'] == t
            previous = plan; offered = plan['offered_times']
        episodes.append(dict(episode=path.name, plans=len(plans)))
    assert len(episodes) == 48 and counts['planning_calls'] > 0
    result = dict(passed=True, episodes=episodes, counts=dict(counts), corruption_cases_rejected=6,
                  untried_not_classified_as_infeasible=True, missed_feasible_window_rate=None, real_safety_probability=None)
    args.output.open('x').write(json.dumps(result, indent=2)+'\n'); print(json.dumps(result['counts'], indent=2))


if __name__ == '__main__': main()
