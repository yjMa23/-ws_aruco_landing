"""Faults and exact closed-cell checks for the zero-LP diagnostic reader."""
import copy
from fractions import Fraction as F
import json
import math
from pathlib import Path
import tempfile
import unittest
from verify_leafwise import CELLS, check_range, error_intersection, geometry_checks, leaf_controls, restriction_checker
from verify_direction_windows import dependencies


class LeafwiseReader(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        kernel, _ = dependencies()
        cls.check_restriction = staticmethod(restriction_checker(kernel))

    def fixture(self):
        context = dict(index=0, axis=0, current_time=1000.)
        cell = 26
        start, end = cell/200, (cell+1)/200
        request = dict(id=0, op='range', controls=[[1., 1.]]*8, normalized=[start*4, end*4],
                       context=dict(leaf=0, axis=0, derivative=0, sign=1, branch=0, cell=cell,
                                    start=start, end=end, exact_h=[str(F(start)), str(F(end))]))
        return dict(input=request, output=[1., 1.], not_source_or_control=True), {(0, 0, 1): [1.]*8}, [context], dict(origin=1000.)

    def test_exact_constant_range(self):
        self.assertEqual(check_range(*self.fixture(), self.check_restriction), ((0, 26, 0, 1), (26, 0, 0, 1), 1.))

    def test_wrong_cell_leaf_branch_control_and_clock(self):
        for mutate in (lambda v: v[0]['input']['context'].update(cell=27),
                       lambda v: v[0]['input']['context'].update(leaf=1),
                       lambda v: v[0]['input']['context'].update(branch=1),
                       lambda v: v[0]['input']['controls'][0].__setitem__(0, 0.),
                       lambda v: v[2][0].update(current_time=999.9),
                       lambda v: v[0]['input'].update(normalized=[.6, .7])):
            values = self.fixture()
            mutate(values)
            with self.assertRaises(ValueError):
                check_range(*values, self.check_restriction)

    def test_underbound_or_nonfinite_range_rejected(self):
        for upper in (math.nextafter(1., -math.inf), math.inf, math.nan):
            values = self.fixture()
            values[0]['output'] = [0., upper]
            with self.assertRaises(ValueError):
                check_range(*values, self.check_restriction)

    def test_missing_control_or_leaf_rejected(self):
        record = dict(id=0, result=dict(valid=True), upper=1.,
                      context=dict(leaf=0, axis=0, derivative=0, branch=0, sign=1, control=0))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'incomplete.jsonl'
            path.write_text(json.dumps(record)+'\n')
            with self.assertRaisesRegex(ValueError, 'omitted'):
                leaf_controls(path, [dict(index=0, axis=0)])

    def errors(self):
        return [[[[ -1., 1.] for _ in range(3)] for _ in range(6)] for _ in range(200)]

    def maxima(self):
        return {(k, a, d, s): .5 for k in CELLS for a in range(6) for d in range(3) for s in (1, -1)}

    def test_intersection_changes_only_three_cells(self):
        baseline = self.errors()
        before = copy.deepcopy(baseline)
        raw, shared = error_intersection(self.maxima(), baseline)
        self.assertEqual(baseline, before)
        self.assertEqual(set(raw), {'25', '26', '31'})
        for k in range(200):
            self.assertEqual(shared[k], [[[ -.5, .5] for _ in range(3)] for _ in range(6)] if k in CELLS else baseline[k])

    def test_empty_intersection_rejected(self):
        maxima = self.maxima()
        maxima[(26, 0, 0, -1)] = -2.
        maxima[(26, 0, 0, 1)] = 3.
        with self.assertRaisesRegex(ValueError, 'empty certified'):
            error_intersection(maxima, self.errors())

    def test_unchanged_geometry_cell_must_match_every_field(self):
        errors = [[[[0., 0.] for _ in range(3)] for _ in range(6)] for _ in range(200)]
        snapshot = dict(origin=1000., axes=[dict(curve={}) for _ in range(6)], continuous=dict(rate=[0., 0.]))
        baseline = dict(cells=[dict(start=k/200, end=(k+1)/200, axis_error=errors[k], balls=[1.]*4,
                            ideal_gap_budget_m=.0049, inside_original_task=True, ideal_cell_sufficient=True) for k in range(200)])
        result = copy.deepcopy(baseline)
        result.update(variant='leafwise_diagnostic', origin=1000., curves=[{}]*6, rate=[0., 0.], H_s=0,
                      not_actual_source_or_control_or_plant=True, ideal_inside_cells=200, minimum_inside_ideal_gap_m=.0048)
        for k in CELLS:
            result['cells'][k]['ideal_gap_budget_m'] = .0048
        geometry = type('ExactZeroGeometry', (), {'gap': staticmethod(lambda *args: F(0))})
        self.assertEqual(set(geometry_checks(result, errors, baseline, snapshot, geometry)), {'25', '26', '31'})
        result['cells'][100]['balls'][0] = 2.
        with self.assertRaisesRegex(ValueError, 'unchanged cell'):
            geometry_checks(result, errors, baseline, snapshot, geometry)


if __name__ == '__main__':
    unittest.main()
