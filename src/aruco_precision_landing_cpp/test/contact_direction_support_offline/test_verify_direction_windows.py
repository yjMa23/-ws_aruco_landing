"""Small corrupt-link and exact clock regressions for the independent reader."""
from fractions import Fraction as F
import copy
import math
from pathlib import Path
import unittest
from verify_direction_windows import check_query, check_transfer, decision, pair


class DirectionWindowLinks(unittest.TestCase):
    def fixture(self):
        context = {'axis': 0}
        matrix = dict(columns=2, matrix_sha256='qualified-matrix')
        power = {(0, 0, 0, 'q', 0): [[1., 1.]]*8,
                 (0, 0, 0, 'q', 1): [[2., 2.]]*8,
                 (0, 0, 0, 'a', 1): [[.5, .5]]*8}
        record = dict(id=1, matrix=0, matrix_sha256='qualified-matrix',
                      context=dict(leaf=0, axis=0, derivative=0, branch=0, sign=1, control=1),
                      controls=[[1., 1.], [2., 2.]], additive=[.5, .5], q=[1., 2.], objective_pad=0., upper=3.5,
                      result=dict(valid=True, status=0, dual=[1.], bound=3.))
        return record, [context], [matrix], power

    def test_fixed_objective_link(self):
        self.assertEqual(check_query(*self.fixture()), ((0, 0, 0, 1), 1, 0))

    def test_changed_context_controls_or_midpoint_rejected(self):
        for mutate in (lambda x: x.update(id=0), lambda x: x['context'].update(axis=1),
                       lambda x: x.update(controls=[[0., 0.], [2., 2.]]), lambda x: x.update(q=[0., 2.]),
                       lambda x: x.update(matrix_sha256='other-matrix'), lambda x: x.update(upper=3.)):
            values = self.fixture()
            mutate(values[0])
            with self.assertRaises(ValueError):
                check_query(*values)

    def test_negative_raw_dual_rejected(self):
        values = self.fixture()
        values[0]['result']['dual'] = [-1e-300]
        with self.assertRaisesRegex(ValueError, 'negative-dual'):
            check_query(*values)

    def test_closed_cells_delay_does_not_preserve_original_Tc(self):
        cells = [dict(start=0., end=.05, ideal_cell_sufficient=True),
                 dict(start=.05, end=.11, ideal_cell_sufficient=True),
                 dict(start=.11, end=.2, ideal_cell_sufficient=False)]
        value = decision(cells, F(.05), F(.1))
        self.assertEqual(F(value['longest_exact']), F(.11))
        self.assertEqual(F(value['remaining_exact']), F(.11)-F(.05))
        self.assertFalse(value['retains_Tc'])
        self.assertEqual(value['intervals_exact'], [['0', str(F(.11))]])

    def test_gap_in_good_cells_is_not_filled(self):
        cells = [dict(start=0., end=.1, ideal_cell_sufficient=True),
                 dict(start=.1, end=.2, ideal_cell_sufficient=False),
                 dict(start=.2, end=.3, ideal_cell_sufficient=True)]
        value = decision(cells, F(0), F(.1))
        self.assertEqual(len(value['intervals_exact']), 2)
        self.assertEqual(F(value['longest_exact']), F(.1))

    def test_invalid_interval_rejected(self):
        for value in ([1., 0.], [0., math.inf], [0., math.nan]):
            with self.assertRaises(ValueError):
                pair(value)

    def transfer_fixture(self):
        problem = dict(columns=2, a=[1., 0.], b=[.5], rhs_revision=2)
        context = dict(episode=0, axis=0, generation=0, leaf=7, spec={}, current_time=1.)
        support = dict(derivative=0, sign=1, tau=0., rows=[0], weights=[1.], q=[1., 0.])
        source = dict(episode=0, axis=0, axis_generation=0, leaf=7, spec={}, rhs_revision=2,
                      record='current_query_proof', frame_id=193, query_time=1., time=1., observed_clock=1.,
                      initial_rows=1, supports=[support])
        failed = dict(valid=False, status=0, dual=[-1e-15], primal=[.5, 0.], bound=None,
                      highs_raw=dict(success=True, ineqlin=dict(marginals=[1e-15])))
        original = dict(q=[1., 0.], context=dict(derivative=0, branch=0, control=0, sign=1), result=failed, upper=None)
        candidate = dict(source='ORIGINAL_SPARSE', rows=[0], weights=[1.], dual=[1.], bound=.5,
                         rhs_exact='1/2', residual_exact=['0', '0'], bound_exact='1/2')
        transfer = dict(source_key=[0, 0, 0, 7], rhs_revision=2, source_spec={}, source_frame_id=193,
                        source_query_time=1., source_time=1., source_observed_clock=1., source_raw='/original',
                        source_raw_sha256='frozen-source', source_support=support, candidates=[candidate],
                        selected_source='ORIGINAL_SPARSE', selected_rows=[0], selected_weights=[1.])
        record = dict(original, upper=.5, result=dict(source='CURRENT_ENDPOINT_ORIGINAL_WITNESS_TRANSFER',
                      discovery_result=failed, primal=[.5, 0.], transfer=transfer, dual=[1.], bound=.5, certified_bound=.5))
        return record, original, context, problem, source, Path('/original'), 'frozen-source'

    def test_transfer_uses_original_witness_and_keeps_failed_dual(self):
        check_transfer(*self.transfer_fixture())

    def test_wrong_version_selected_source_or_failed_record_rejected(self):
        for mutate in (lambda x: x[0]['result']['transfer'].update(rhs_revision=3),
                       lambda x: x[0]['result']['transfer'].update(selected_source='NEW_DUAL_POSITIVE_PART'),
                       lambda x: x[0]['result'].update(discovery_result={}),
                       lambda x: x[0]['result'].update(dual=[0.])):
            values = copy.deepcopy(self.transfer_fixture())
            mutate(values)
            with self.assertRaises(ValueError):
                check_transfer(*values)


if __name__ == '__main__':
    unittest.main()
