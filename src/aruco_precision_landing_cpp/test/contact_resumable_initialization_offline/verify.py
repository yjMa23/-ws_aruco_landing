"""Original snapshot events and real-paced clock audit; never runs source/solver."""
import argparse
import hashlib
import importlib.util
from itertools import zip_longest
import json
import lzma
from pathlib import Path
from clocks import clock_sample, integer, need


def mask(root):
    path = root/'build/contact_current_state_capture_prefix_20261019/reader/contact_persistent_forest_offline/replay_cold_stream.py'
    spec = importlib.util.spec_from_file_location('original_closed_timing_mask', path); module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def reference(path):
    result = []; count = 0; started = False
    with lzma.open(path, 'rb') as stream:
        for line in stream:
            if b'"record":"bootstrap_node"' in line:
                started = True
            if started:
                value = json.loads(line); need(value['frame_id'] == 100, 'ORIGINAL_SNAPSHOT100'); result.append(line)
                if value['record'] == 'persistent_axis_initialized':
                    count += 1
                    if count == 6:
                        break
    need(count == 6, 'FULL_REFERENCE_INITIALIZATION'); return result


def unchanged_events(expected, actual, token):
    for index, (a, b) in enumerate(zip_longest(expected, actual)):
        need(a is not None and b is not None and token.sub(rb'\1#', a) == token.sub(rb'\1#', b), 'FULL_ORIGINAL_SNAPSHOT_LITERAL_'+str(index))


def verify(root, actual, baseline):
    raw = baseline/'native_raw.jsonl.xz'; need(hashlib.sha256(raw.read_bytes()).hexdigest() == '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971', 'FROZEN_ORIGINAL_CAPTURE')
    old = reference(raw); timing = mask(root); trace = json.loads((actual/'clock_trace.json').read_bytes())
    source = actual/'inputs/frames.json'; need(hashlib.sha256(source.read_bytes()).hexdigest() == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade', 'ORIGINAL_OBSERVATIONS')
    data = json.loads(source.read_bytes()); packets = [json.loads(line) for line in (actual/'attempted_input.jsonl').read_bytes().splitlines()]
    need(len(data) == len(packets) == 194, 'ALL_ACTUAL_INPUT_PACKETS')
    for i, packet in enumerate(packets):
        need(json.dumps(packet['frame'], sort_keys=True, allow_nan=False) == json.dumps(data[i], sort_keys=True, allow_nan=False) and packet['send_start_ns'] == trace['sends'][i]['send_start_ns'] and packet['scheduled_ns'] == trace['sends'][i]['scheduled_ns'], 'ACTUAL_INPUT_PAYLOAD_AND_CLOCK')
    need(trace['actual_paced_observations'] is True and trace['actual_controller_chain'] is False and len(trace['sends']) == len(trace['received']) == 194, 'ALL_REAL_PACED_CLOCKS')
    publication = {x['id']: x['received_complete_ns'] for x in trace['received']}; need(len(publication) == 194, 'UNIQUE_PUBLICATIONS')
    events = []; frames = []; current = None; summary = None; snapshots = []; nodes = retained = phases = steps = 0; axis_done = 0; first_ready = -1; received_count = 0; snapshot_count = sum(f['available'] for f in data[:101])
    with (actual/'native_raw.jsonl').open('rb') as stream:
        for line in stream:
            e = json.loads(line); kind = e['record']
            if kind == 'initialization_frame_start':
                need(current is None and e['id'] == len(frames) and e['origin'] == 1000.+e['id']*.05 and e['H_s'] == 0, 'FRAME_START_ORDER'); current = e; continue
            if kind == 'initialization_summary':
                need(current is None and summary is None, 'FINAL_SUMMARY_ORDER'); summary = e; continue
            need(current is not None and summary is None, 'NO_EVENTS_OUTSIDE_CYCLE')
            if kind != 'initialization_frame':
                need(current['id'] >= 100 and e['frame_id'] == e['tick'] == 100 and e['episode'] == e['axis_generation'] == 0 and e['observed_clock'] == 1005., 'SNAPSHOT_NOT_CURRENT_EXECUTION')
                events.append(line)
                if kind == 'bootstrap_node':
                    nodes += 1; retained += e['kind'] == 'RETAINED'; phases += ('phase' in e)+('refined_phase' in e)
                if kind == 'persistent_axis_initialized':
                    axis_done += 1
                continue
            i = len(frames); need(e['id'] == i and e['origin'] == current['origin'] and i in publication, 'ALL_FRAME_IDENTITIES')
            received_count += data[i]['available']; need(e['received_history_sizes'] == [received_count]*6 and e['snapshot_history_sizes'] == ([snapshot_count]*6 if i >= 100 else [0]*6), 'ALL_OBSERVATIONS_RETAINED_SNAPSHOT_NOT_ADVANCED')
            send = trace['sends'][i]; need(type(send['id']) is int and send['id'] == i and integer(send['scheduled_ns']) == integer(trace['start_ns'])+i*50_000_000 and integer(send['send_start_ns']) == e['send_start_ns'] and send['scheduled_ns'] == e['scheduled_ns'], 'OBSERVATION_CLOCK_NOT_RESET')
            need(integer(send['sent_complete_ns']) >= send['send_start_ns'], 'SEND_COMPLETION_CLOCK'); sample = clock_sample(current, e, publication[i]); steps += e['slice_steps']
            need(e['completed_axes'] == axis_done and type(e['all_snapshot_initialized']) is bool and e['all_snapshot_initialized'] == (axis_done == 6), 'INITIALIZATION_COMPLETION')
            if i < 100:
                need(e['snapshot_id'] is None and e['snapshot_observed'] is None and e['slice_steps'] == 0 and e['reason'] == 'WAIT_SNAPSHOT', 'NO_EARLY_INITIALIZATION')
            else:
                need(e['snapshot_id'] == 100 and e['snapshot_observed'] == 1005. and len(e['received_history_sizes']) == len(e['snapshot_history_sizes']) == 6 and all(a >= b for a, b in zip(e['received_history_sizes'], e['snapshot_history_sizes'])), 'SNAPSHOT_AND_OBSERVATION_BACKLOG')
                need(e['reason'] == ('SNAPSHOT_INITIALIZED_NOT_CAUGHT_UP' if axis_done == 6 else 'INITIALIZING'), 'NO_FAKE_CURRENT_READY')
                if axis_done == 6 and first_ready < 0:
                    first_ready = i
                snapshots.append(dict(id=i, received_history_sizes=e['received_history_sizes'], snapshot_history_sizes=e['snapshot_history_sizes']))
            sample.update(completed_axes=axis_done, slice_steps=e['slice_steps'], active_init_ns=e['active_init_ns'], max_step_ns=e['max_step_ns'],
                          snapshot_age_at_publication_ns=publication[i]-(trace['start_ns']+100*50_000_000) if i >= 100 else None); frames.append(sample); current = None
    need(len(frames) == 194 and summary is not None and summary['frames'] == 194 and summary['nodes'] == nodes == 544 and retained == 275 and phases == 1088 and summary['steps'] == steps == 831 and axis_done == summary['completed_axes'] == 6 and summary['snapshot_ready_id'] == first_ready, 'COMPLETE_ORIGINAL_INITIALIZATION')
    need(summary['H_s'] == 0 and summary['source_gate_pass'] is summary['full_offline_goal_pass'] is False, 'SUMMARY_NO_SOURCE_QUALIFICATION')
    unchanged_events(old, events, timing.TOKEN)
    misses = [x['id'] for x in frames if x['observation_miss']]; send_misses = [x['id'] for x in frames if x['send_miss']]
    return dict(pass_snapshot_literal=True, initialization_events=len(events), nodes=nodes, retained=retained, phase_records=phases, initialization_steps=steps,
                snapshot_ready_id=first_ready, pass_snapshot_ready_by193=100 <= first_ready <= 193, observation_misses=misses, send_misses=send_misses,
                maximum_observation_to_publication_ms=max(x['observation_to_publication_ns'] for x in frames)/1e6,
                maximum_send_to_publication_ms=max(x['send_to_publication_ns'] for x in frames)/1e6,
                snapshot_age_when_initialized_ms=frames[first_ready]['snapshot_age_at_publication_ns']/1e6 if first_ready >= 0 else None,
                pass_initialization_slice=not misses and not send_misses and 100 <= first_ready <= 193,
                all_initialization_and_slow_samples_retained=True, samples=frames, snapshots=snapshots,
                source_gate_pass=False, adoptable_window_pass=False, full_offline_goal_pass=False)


def main():
    p = argparse.ArgumentParser()
    for k in ('root', 'actual', 'baseline', 'output'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); result = verify(a.root, a.actual, a.baseline)
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('samples', 'snapshots')}))


if __name__ == '__main__':
    main()
