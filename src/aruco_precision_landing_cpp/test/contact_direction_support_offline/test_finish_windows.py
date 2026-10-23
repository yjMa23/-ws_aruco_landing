"""Coverage/maxima checks only; no real support or geometry run."""
import copy
import itertools
import unittest
from finish_windows import aggregate


class FinishWindows(unittest.TestCase):
    contexts = [dict(index=0, axis=0), dict(index=1, axis=0)]
    domains = [[0., 1.]]

    def records(self):
        result = []
        for leaf, d, s, k in itertools.product(range(2), range(3), (1, -1), range(8)):
            result.append(dict(id=len(result), context=dict(leaf=leaf, axis=0, derivative=d,
                branch=0, sign=s, control=k), upper=leaf+k/10., result=dict(valid=True, status=0)))
        return result

    def test_exact_coverage_maxima_and_owners(self):
        rows = aggregate(self.records(), self.contexts, self.domains)
        self.assertEqual(len(rows), 6)
        for row in rows:
            self.assertEqual(row['owners'], [1]*8)
            self.assertEqual(row['controls'], [1.+k/10. for k in range(8)])

    def test_missing_duplicate_and_wrong_axis_rejected(self):
        rows = self.records()
        with self.assertRaises(AssertionError):
            aggregate(rows[:-1], self.contexts, self.domains)
        for change in ['duplicate', 'axis', 'status', 'nonfinite']:
            bad = copy.deepcopy(rows)
            if change == 'duplicate':
                bad[-1]['context'] = bad[-2]['context']
            elif change == 'axis':
                bad[-1]['context']['axis'] = 1
            elif change == 'status':
                bad[-1]['result']['status'] = 1
            else:
                bad[-1]['upper'] = float('nan')
            with self.assertRaises(AssertionError):
                aggregate(bad, self.contexts, self.domains)


if __name__ == '__main__':
    unittest.main()
