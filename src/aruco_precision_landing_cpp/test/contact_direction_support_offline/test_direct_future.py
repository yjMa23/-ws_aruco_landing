"""Producer shape/merge/rejection tests with synthetic results and no LP calls."""
import copy
from fractions import Fraction as F
import unittest
from unittest.mock import patch
import direct_future as d


class DirectFuture(unittest.TestCase):
    def fixture(self):
        p = dict(columns=2, a=[1., 0.], b=[1.])
        p['matrix_sha256'] = d.matrix_sha(p)
        result = dict(valid=True, status=0, dual=[1.], primal=[0., 0.], bound=.5)
        c = dict(index=0, axis=0, rhs_revision=2, spec={'original': True})
        request = dict(id=0, context=c, model=dict(key=[0, 0, 0, 0]), tau_index=0, tau=.15,
                       origin=1009.65, current_time=1009.65, curve={'original': True}, sign=1)
        direction = dict(q=[1., 0.], additive=[.1, .1])
        return p, result, request, direction

    def test_existing_result_exact_upper_and_no_mutation(self):
        p, result, request, direction = self.fixture()
        before = copy.deepcopy(result)
        with patch.object(d, 'discover', side_effect=AssertionError('no LP allowed in unit')):
            record = d.support_record(request, direction, p, result)
        self.assertEqual(result, before)
        self.assertGreaterEqual(F(record['upper']), F(.5)+F(.1))
        self.assertEqual(record['matrix_sha256'], p['matrix_sha256'])
        self.assertEqual(record['q'], direction['q'])

    def test_negative_nonfinite_timeout_failed_or_bad_shape_not_consumed(self):
        for changes in [dict(dual=[-1e-100]), dict(dual=[float('nan')]), dict(status=1),
                        dict(timed_out=True), dict(primal=[]), dict(bound=None), dict(valid=False)]:
            p, result, request, direction = self.fixture()
            result.update(changes)
            self.assertFalse(d.accepted(result, p))
            self.assertIsNone(d.support_record(request, direction, p, result)['upper'])

    def records(self):
        contexts = [dict(index=i, axis=i) for i in range(6)]
        records = []
        for ti, tau in enumerate((.15, .16)):
            for c in contexts:
                for sign in (1, -1):
                    records.append(dict(id=len(records), tau_index=ti, tau=tau, upper=.1+c['axis']/100,
                        context=dict(leaf=c['index'], axis=c['axis'], derivative=0, sign=sign, tau_index=ti, tau=tau),
                        result=dict(valid=True, status=0)))
        return records, contexts

    def test_complete_two_point_union(self):
        source, contexts = self.records()
        unions = d.union_errors(source, contexts)
        self.assertEqual(len(unions), 2)
        self.assertEqual(unions[0]['errors'][0], [-.1, .1])
        self.assertEqual(unions[1]['owners'], [[i, i] for i in range(6)])

    def test_missing_duplicate_wrong_direction_time_and_nonfinite_rejected(self):
        source, contexts = self.records()
        with self.assertRaises(AssertionError):
            d.union_errors(source[:-1], contexts)
        for field in ['duplicate', 'direction', 'time', 'nonfinite']:
            bad = copy.deepcopy(source)
            if field == 'duplicate':
                bad[-1]['context'] = bad[-2]['context']
            elif field == 'direction':
                bad[-1]['context']['derivative'] = 1
            elif field == 'time':
                bad[-1]['tau'] = .17
            else:
                bad[-1]['upper'] = float('nan')
            with self.assertRaises(AssertionError):
                d.union_errors(bad, contexts)


if __name__ == '__main__':
    unittest.main()
