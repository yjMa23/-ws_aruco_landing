"""Read-only inclusive cost ledger and frozen-gate decision; no new candidate run."""
import argparse
import json
from pathlib import Path
from integer_reader import frames, need
from run import save


def main():
    p = argparse.ArgumentParser(); p.add_argument('--run', type=Path, required=True); a = p.parse_args(); r = a.run
    records = frames((r/'actual/raw.cbor').read_bytes()); summary = records[-1]; need(summary['record'] == 'summary', 'NATIVE_SUMMARY')
    independent = json.loads((r/'independent_report.json').read_bytes()); integer = json.loads((r/'independent_integer.json').read_bytes()); process = json.loads((r/'actual/process.json').read_bytes())
    u = [x for x in records if x['record'] == 'upper']; l = [x for x in records if x['record'] == 'lower']; groups = [x for x in records if x['record'] == 'group']
    upper_s = sum(x['total_s'] for x in u); support_s = sum(x['raw']['total_s'] for x in u); lower_s = sum(x['total_s'] for x in l)
    phase_s = sum(x['phase']['total_s'] for x in l if x['phase_called']); backend_s = sum(x['raw']['backend']['total_s'] for x in u if x['raw']['backend_attempted'])
    need(summary['upper_calls'] == len(u) and summary['lower_calls'] == len(l), 'COUNTS')
    ledger = dict(math_ms=summary['math_ms'], full_parent_ms=process['full_parent_s']*1000,
        upper_inclusive_ms=1000*upper_s, upper_query_slot_child_ms=1000*support_s, upper_fixed_native_child_ms=1000*backend_s,
        upper_other_ms=1000*(upper_s-support_s), lower_inclusive_ms=1000*lower_s, lower_phase_child_ms=1000*phase_s,
        frame_setup_ms=summary['math_ms']-sum(x['math_ms'] for x in groups),
        frame_qr_refresh_callback_encoding_and_other_ms=summary['math_ms']-1000*(upper_s+lower_s),
        parent_outside_math_ms=process['full_parent_s']*1000-summary['math_ms'],
        child_fields_included_in_their_parent_do_not_add=True, no_per_model_cold_constructor_timer_claim=True,
        all_initialization_and_slow_calls_retained=True, cold_current_P_screen_not_causal_source=True)
    checks = dict(math=independent['pass_math'] and integer['pass_independent_integer_points'], upper_calls=len(u)<=134,
                  lower_calls=len(l)<=67, phases=sum(x['phase_called'] for x in l)<=34, math_cost=summary['math_ms']<=25., parent_cost=process['full_parent_s']<=.450)
    gate = dict(checks=checks, pass_candidate=all(checks.values()), fixed_cold_oracle_stopped=not all(checks.values()), source_gate_pass=False, adoptable_window_pass=False, full_offline_goal_pass=False)
    save(r/'cost_ledger.json', ledger); save(r/'gate.json', gate); print(json.dumps(dict(gate=gate,ledger=ledger)))


if __name__ == '__main__':
    main()
