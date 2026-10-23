"""Small synthetic coverage/clock/intersection checks, no real native run."""
import copy
import itertools
import unittest
from leafwise_probe import CELLS, leaf_controls, range_inputs, combine


class LeafwiseProbe(unittest.TestCase):
    contexts = [dict(index=i, axis=i, current_time=1000.) for i in range(6)]
    snapshot = dict(origin=1000., axes=[dict(current_time=1000.) for _ in range(6)])

    def controls(self):
        result = []
        for leaf, d, b, s, k in itertools.product(range(6), range(3), range(3), (1, -1), range(8)):
            result.append(dict(id=len(result), context=dict(leaf=leaf, axis=leaf, derivative=d,
                branch=b, sign=s, control=k), upper=.2, result=dict(valid=True, status=0)))
        return result

    def ranges(self):
        controls = leaf_controls(self.controls(), self.contexts)
        requests = list(range_inputs(self.snapshot, self.contexts, controls))
        for i, request in enumerate(requests):
            request['id'] = i
        return [dict(input=r, output=[.1, .2]) for r in requests]

    def test_complete_controls_and_causal_three_cell_requests(self):
        controls = leaf_controls(self.controls(), self.contexts)
        requests = list(range_inputs(self.snapshot, self.contexts, controls))
        self.assertEqual(len(requests), 3*6*3*2)
        self.assertEqual(requests[0]['normalized'], [.5, .52])
        self.assertEqual(requests[0]['controls'], [[.2, .2]]*8)

    def test_missing_control_duplicate_nonfinite_and_wrong_cell_rejected(self):
        records = self.controls()
        with self.assertRaises(AssertionError):
            leaf_controls(records[:-1], self.contexts)
        for field in ['duplicate', 'nonfinite']:
            bad = copy.deepcopy(records)
            if field == 'duplicate':
                bad[-1]['context'] = bad[-2]['context']
            else:
                bad[-1]['upper'] = float('nan')
            with self.assertRaises(AssertionError):
                leaf_controls(bad, self.contexts)
        with self.assertRaises(AssertionError):
            list(range_inputs(self.snapshot, self.contexts, {}, [25, 26, 30]))

    def test_wrong_causal_age_rejected(self):
        bad = copy.deepcopy(self.snapshot)
        bad['axes'][0]['current_time'] -= .05
        with self.assertRaises(AssertionError):
            list(range_inputs(bad, self.contexts, {}))

    def test_intersection_and_other197_literal_identity(self):
        prior = [[[[-.3, .3] for _ in range(3)] for _ in range(6)] for _ in range(200)]
        raw, shared = combine(self.ranges(), self.contexts, prior)
        self.assertEqual(set(raw), set(map(str, CELLS)))
        self.assertEqual(shared[25][0][0], [-.2, .2])
        self.assertTrue(all(shared[i] == prior[i] for i in range(200) if i not in CELLS))
        prior[25][0][0] = [.25, .3]
        with self.assertRaisesRegex(AssertionError, 'contradiction'):
            combine(self.ranges(), self.contexts, prior)

    def test_missing_duplicate_nonfinite_and_reversed_range_rejected(self):
        records = self.ranges()
        prior = [[[[-.3, .3] for _ in range(3)] for _ in range(6)] for _ in range(200)]
        with self.assertRaises(AssertionError):
            combine(records[:-1], self.contexts, prior)
        for field in ['duplicate', 'nonfinite', 'reversed']:
            bad = copy.deepcopy(records)
            if field == 'duplicate':
                bad[-1]['input']['context'] = bad[-2]['input']['context']
            else:
                bad[-1]['output'] = [float('nan'), .2] if field == 'nonfinite' else [.3, .2]
            with self.assertRaises(AssertionError):
                combine(bad, self.contexts, prior)


if __name__ == '__main__':
    unittest.main()
