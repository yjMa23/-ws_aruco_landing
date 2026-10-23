"""Synthetic literal, tree and complete-ledger faults; never execute the source."""
import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import verify_cost as v


def encoded(value):
    return (json.dumps(value, separators=(',', ':'), allow_nan=False)+'\n').encode()


def fixed_frames():
    frames, clocks = [], []
    for i in range(251):
        ready = 100 <= i < 220 or i == 250
        frames.append(dict(record='frame', id=i, episode=0, tick=i, origin=1000.+i*.05,
            ready=ready, proof_snapshot=i == 100, recapture=i == 247,
            parse_s=.001, append_s=.001, initialize_s=.001 if i in (100, 250) else 0.,
            predict_s=.001, continuous_s=.001, H_s=0, actual_clock_s=1000.+i*.05))
        clocks.append(dict(record='frame_timing', id=i, ready=ready,
            includes_initialization=i in (100, 250), through_frame_json_flush_s=.01, H_s=0))
    return frames, clocks


def stream():
    frames, clocks = fixed_frames()
    return encoded(dict(record='setup', envelope_construct_s=.001, H_s=0))+b''.join(
        encoded(frame)+encoded(clock) for frame, clock in zip(frames, clocks))


def node(index, parent, name, inclusive, children=0, calls=1):
    return dict(id=index, parent=parent, name=name, calls=calls, inclusive_ns=inclusive,
        children_ns=children, exclusive_ns=inclusive-children, counters={}, legacy_metrics={})


def ledger(enabled=True):
    frames, clocks = fixed_frames()
    samples = []
    for frame, clock in zip(frames, clocks):
        nodes = [node(0, -1, 'frame', 100000000, 60000000 if enabled else 0)]
        if enabled:
            nodes.extend([node(1, 0, 'predict', 60000000, 20000000), node(2, 1, 'support', 20000000, calls=10)])
            nodes[2]['legacy_metrics'] = {'solve_s': dict(calls=10, total_s=.01, label='nested_legacy_not_additive')}
        samples.append(dict(**{k: frame[k] for k in ('id', 'episode', 'tick', 'origin', 'ready')},
            includes_initialization=clock['includes_initialization'], complete=True, whole_ns=100000000, nodes=nodes))
    return dict(schema='contact_cost_tree_v1', enabled=enabled, complete=True, frames=samples,
        summary={k: v.SUMMARY[k] for k in ('frames', 'ready_frames', 'axis_bootstraps', 'yaw_recaptures')},
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False)


class LiteralChecks(unittest.TestCase):
    def test_exact_twenty_keys_do_not_mask_H_or_clocks(self):
        self.assertEqual(len(v.DURATION_KEYS), 20)
        for key in v.DURATION_KEYS:
            a, _ = v.normalize(encoded(dict(record='proof', **{key: .1}, H_s=0)))
            b, _ = v.normalize(encoded(dict(record='proof', **{key: .2}, H_s=0)))
            self.assertEqual(a, b)
        for key in ('H_s', 'origin', 'time', 'observed_clock', 'axis_generation', 'unknown_s'):
            a, _ = v.normalize(encoded(dict(record='proof', **{key: 0})))
            b, _ = v.normalize(encoded(dict(record='proof', **{key: 1})))
            self.assertNotEqual(a, b)

    def test_preserves_non_duration_tokens_types_signed_zero_and_unknown_fields(self):
        for first, second in ((b'1', b'1.0'), (b'-0.0', b'0.0'), (b'1e-3', b'0.001')):
            a, _ = v.normalize(b'{"record":"proof","q":'+first+b'}\n')
            b, _ = v.normalize(b'{"record":"proof","q":'+second+b'}\n')
            self.assertNotEqual(a, b)
        self.assertNotEqual(v.normalize(encoded(dict(record='proof', status=0)))[0],
                            v.normalize(encoded(dict(record='proof', status=0, extra=0)))[0])

    def test_rejects_negative_nonfinite_nonnumeric_duplicate_or_truncated_duration(self):
        for raw in (b'-1', b'1e9999', b'NaN', b'null', b'true', b'"0.1"'):
            with self.assertRaises((ValueError, TypeError)):
                v.normalize(b'{"record":"proof","total_s":'+raw+b'}\n')
        for raw in (b'{"record":"proof","x":0,"x":1}\n', b'{"record":"proof"}'):
            with self.assertRaises(ValueError):
                v.normalize(raw)

    def compare(self, mutate=None):
        original = stream()
        variant = original+b''.join([encoded(v.SUMMARY)])
        with tempfile.TemporaryDirectory() as folder:
            paths = [Path(folder)/name for name in ('original', 'control', 'profile')]
            values = [original, variant, variant]
            if mutate:
                values = mutate(values)
            for path, value in zip(paths, values):
                path.write_bytes(value)
            digest = hashlib.sha256(b''.join(v.normalize(line)[0] for line in original.splitlines(keepends=True))).hexdigest()
            return v.compare_streams(*paths, expected_records=503, expected_sha=digest)

    def test_complete_251_original_control_profile_and_summary(self):
        report = self.compare()
        self.assertEqual(report['records'], 504)
        self.assertEqual(len(report['frames']), 251)

    def test_first_data_difference_missing_extra_bad_summary_or_proof_cadence_fails(self):
        mutations = (
            lambda x: [x[0], x[1].replace(b'"H_s":0', b'"H_s":1', 1), x[2]],
            lambda x: [x[0], x[1], x[2].replace(b'"actual_clock_s":1000.0', b'"actual_clock_s":999.0', 1)],
            lambda x: [x[0], x[1], x[2]+encoded(dict(record='extra'))],
            lambda x: [x[0], x[1], x[2].replace(b'"axis_bootstraps":7', b'"axis_bootstraps":8')],
            lambda x: [x[0], x[1], b'\n'.join(x[2].split(b'\n')[1:])],
        )
        for mutate in mutations:
            with self.assertRaises(ValueError):
                self.compare(mutate)


class TreeChecks(unittest.TestCase):
    def check(self, value, enabled=True):
        return v.check_profile(value, *fixed_frames(), enabled)

    def test_complete_tree_and_disabled_root_only(self):
        result = self.check(ledger())
        self.assertEqual(len(result['samples']), 251)
        self.assertEqual(sum(result['exclusive_ns_by_name'].values()), 251*100000000)
        self.assertTrue(result['legacy_metrics_are_not_added_to_exclusive'])
        self.check(ledger(False), False)

    def test_missing_identity_bad_scope_unknown_field_negative_or_duplicated_tree_fails(self):
        mutations = (
            lambda x: x['frames'].pop(),
            lambda x: x['frames'][193].update(origin=1000.),
            lambda x: x.update(source_gate_pass=True),
            lambda x: x.update(extra=0),
            lambda x: x['frames'][0].update(complete=False),
            lambda x: x['frames'][0]['nodes'][2].update(parent=2),
            lambda x: x['frames'][0]['nodes'][2].update(inclusive_ns=-1),
            lambda x: x['frames'][0]['nodes'][0].update(children_ns=80000000, exclusive_ns=20000000),
            lambda x: x['frames'][0]['nodes'][1].update(name='frame', parent=-1),
            lambda x: x['frames'][0]['nodes'][2]['legacy_metrics']['solve_s'].update(label='exclusive'),
            lambda x: x['frames'][0]['nodes'][2]['counters'].update(support_calls=-1),
        )
        for mutate in mutations:
            value = ledger()
            mutate(value)
            with self.assertRaises(ValueError):
                self.check(value)

    def test_frame_must_include_original_flush_and_timing_record(self):
        value = ledger(False)
        for sample in value['frames']:
            sample['whole_ns'] = sample['nodes'][0]['inclusive_ns'] = 100
            sample['nodes'][0]['exclusive_ns'] = 100
        with self.assertRaisesRegex(ValueError, 'omits old frame'):
            self.check(value, False)


class ParentChecks(unittest.TestCase):
    def values(self):
        parent = dict(exclusive_phases_ns={k: 100 for k in v.PARENT_PHASES}, measured_parent_wall_ns=2000,
            exclusive_residual_ns=1200, concurrent_feeder_wall_ns=1500,
            rule='exclusive phases may be summed; feeder and child are overlapping, never added',
            frames=251, H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
        outer = dict(command=['python', 'collector', '--worker'], exit_code=0, start_monotonic_ns=100,
            end_monotonic_ns=2600, outer_wall_ns=2500, scope='complete worker through exit', collector_sha256='a'*64,
            H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
        return parent, outer

    def test_complete_parent_and_outer_keep_concurrency_separate(self):
        result = v.check_parent(*self.values())
        self.assertTrue(result['overlapping_wall_and_CPU_are_not_added'])

    def test_negative_double_counted_concurrent_unknown_or_short_outer_fails(self):
        mutations = (
            lambda p, o: p.update(exclusive_residual_ns=-1),
            lambda p, o: p['exclusive_phases_ns'].update(read_wait=1600),
            lambda p, o: p.update(concurrent_feeder_wall_ns=3000),
            lambda p, o: p['exclusive_phases_ns'].update(concurrent_feeder=0),
            lambda p, o: o.update(outer_wall_ns=1000, end_monotonic_ns=1100),
            lambda p, o: o.update(exit_code=1),
        )
        for mutate in mutations:
            parent, outer = self.values()
            mutate(parent, outer)
            with self.assertRaises(ValueError):
                v.check_parent(parent, outer)

    def test_all_samples_slow_initialization_target_and_recapture_retained(self):
        values = [.001]*251
        values[100], values[193], values[250] = 2., .08, .1
        report = v.sample_report(values)
        self.assertEqual(report['groups']['all']['samples'], 251)
        self.assertEqual(report['groups']['all']['deadline_50ms_misses'], 3)
        self.assertEqual([p['id'] for p in report['over50ms']], [100, 193, 250])
        self.assertEqual(report['groups']['recapture']['samples'], 4)


if __name__ == '__main__':
    unittest.main()
