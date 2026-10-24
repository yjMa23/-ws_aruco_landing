"""Read-only causes and complete original continuous-window/latency comparison."""
import argparse
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
from verify import need, residuals, same
from run_source import info, save


def failure(record):
    source, target = record['source'], record['target']; reason = record['reason']
    out = dict(reason=reason, key=target['key'], frame=target['frame_id'])
    if reason == 'CURRENT_P_NOT_CERTIFIED':
        old = residuals(source['problem'], record['mean']); new = residuals(target['problem'], record['mean']); first = next((i for i, x in enumerate(new) if x > 0), None)
        out.update(kind='interval_only' if max(new) <= 0 else 'outside_current_P', source_max_exact=str(max(old)), target_max_exact=str(max(new)), first_positive_row=first,
                   first_positive_exact=str(new[first]) if first is not None else None)
    elif reason == 'SOURCE_POINT_UNAVAILABLE_OR_NUMERIC_INVALID':
        n = source['problem']['columns']; missing = []; alternatives = []
        for i, point in enumerate(source['points']):
            if len(point) == n:
                continue
            missing.append(i); raw = source['results'][i]
            for label, value in (('fallback', raw.get('fallback')), ('backend', raw.get('backend'))):
                if value is None or len(value.get('primal', [])) != n:
                    continue
                values = residuals(source['problem'], value['primal']); alternatives.append(dict(query=i, kind=label, numeric=max(values) <= F(1e-9), maximum_exact=str(max(values))))
        out.update(kind='missing_or_numeric_invalid_cache', missing_indices=missing, existing_raw_candidates=alternatives,
                   no_alternative_mean_constructed=True)
    else:
        out['kind'] = 'other_rejection'
    return out


def windows(cells, delay):
    need(len(cells) == 200, 'ALL_CELLS'); runs = []
    for i, c in enumerate(cells):
        need(c['start'] == i/200 and c['end'] == (i+1)/200, 'ORIGINAL_CELL_CLOCK')
        if c['ideal_cell_sufficient']:
            a, b = F(c['start']), F(c['end'])
            if runs and runs[-1][1] == a:
                runs[-1][1] = b
            else:
                runs.append([a, b])
    remaining = [[max(a, delay), b] for a, b in runs if b > max(a, delay)]
    return dict(all_intervals_exact=[[str(a), str(b)] for a, b in runs], after_source_duration_only_exact=[[str(a), str(b)] for a, b in remaining],
                longest_ideal_s=float(max((b-a for a, b in runs), default=F(0))), longest_after_source_duration_only_s=float(max((b-a for a, b in remaining), default=F(0))),
                additional_arrival_handoff_adoption_costs_not_measured=True, actual_adoptable_window_pass=False)


def snapshots(path):
    frames = {}; times = {}
    with lzma.open(path, 'rb') as stream:
        for line in stream:
            if b'"record":"frame"' in line or b'"record":"frame_timing"' in line:
                e = json.loads(line)
                if e['id'] in (100, 193):
                    (frames if e['record'] == 'frame' else times)[e['id']] = e
    need(set(frames) == set(times) == {100, 193}, 'BOTH_ORIGINAL_SNAPSHOTS'); return frames, times


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'evidence', 'actual', 'baseline'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); report = json.loads((a.evidence/'independent_report.json').read_bytes()); records = []; counts = {}
    with (a.actual/'proposals.jsonl').open() as stream:
        for line in stream:
            e = json.loads(line)
            if e['record'] == 'witness_candidate' and e['target']['frame_id'] == 193 and not e['valid']:
                d = failure(e); records.append(d); counts[d['kind']] = counts.get(d['kind'], 0)+1
    save(a.evidence/'rejection_diagnostics.json', dict(counts=counts, details=records, no_new_LP_QR_source_or_GT=True, fixed_candidate_stopped=True))
    original = a.root/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'; old_frames, _ = snapshots(original); compared = {}
    for label, folder in (('baseline', a.baseline), ('proposals', a.actual)):
        frames, times = snapshots(folder/'native_raw.jsonl.xz'); compared[label] = {}
        for index in (100, 193):
            cells = frames[index]['continuous']['cells']; need(same(cells, old_frames[index]['continuous']['cells']), 'FULL_WINDOW_AND_PHYSICAL_GEOMETRY_UNCHANGED')
            delay = times[index]['through_frame_json_flush_s']; compared[label][index] = dict(source_duration_s=delay, original_reference=frames[index]['axes'][0]['curve'],
                measured_source_duration_only=windows(cells, F(delay)), assumed_50ms_only=windows(cells, F(.05)), all200_cells_identical=True)
    save(a.evidence/'window_invariance_and_latency.json', dict(comparison=compared, same_original_input_reference_clock_and_physical_gate=True,
        no_new_window_improvement=True, Tc_s=.1, radius_m=.005, full_controller_chain_not_run=True, source_gate_pass=False, full_offline_goal_pass=False))
    process = json.loads((a.actual/'process.json').read_bytes()); old_math = json.loads((a.root/'build/contact_joint_proposal_math_20261024/independent_math.json').read_bytes())
    gate = dict(pass_math=report['pass_math'], pass_old_math=old_math['pass_math'], pass_coverage=report['pass_coverage'], pass_mean_cost=report['pass_mean_cost'],
                pass_candidate=report['pass_math'] and report['pass_coverage'] and report['pass_mean_cost'] and old_math['pass_math'] and process['exit_code'] == 0,
                fixed_uniform_mean_stopped=not (report['pass_coverage'] and report['pass_mean_cost']), source_gate_pass=False, adoptable_window_pass=False, full_offline_goal_pass=False)
    save(a.evidence/'gate.json', gate); print(json.dumps(gate))


if __name__ == '__main__':
    main()
