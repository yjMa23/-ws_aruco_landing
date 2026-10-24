"""Raw physical dual/box mapping and no-prepaid producer input regression."""
import copy
import unittest
from reader import directions, normalize_upper


class Mapping(unittest.TestCase):
    def setUp(self):
        physical = [[0., 0.]]*160
        rows = physical[:4]+[[1., 0.], [-1., 0.], [0., 1.], [0., -1.]]+physical[4:]
        self.source = dict(models=[dict(problem=dict(columns=2, a=[x for r in rows for x in r], b=[1.]*164))])
        self.record = dict(leaf=0, initial_rows=4, physical_rows=160, raw=dict(rows=[0, 4, 8], backend_attempted=True, backend=dict(dual=[float(i) for i in range(160)])))

    def test_actual_dual_kept_original_and_only_reader_maps(self):
        before = copy.deepcopy(self.record); r = normalize_upper(self.source, self.record)
        self.assertEqual(before, self.record); d = r['raw']['backend']['dual']
        self.assertEqual(d[:4], [0., 1., 2., 3.]); self.assertEqual(d[4:8], [0.]*4); self.assertEqual(d[8], 4.); self.assertEqual(d[-1], 159.)

    def test_signed_negative_original_dual_is_retained(self):
        self.record['raw']['backend']['dual'][4] = -.25
        self.assertEqual(normalize_upper(self.source, self.record)['raw']['backend']['dual'][8], -.25)

    def test_incorrect_physical_row_count_rejected(self):
        self.record['physical_rows'] -= 1
        with self.assertRaises(ValueError):
            normalize_upper(self.source, self.record)

    def test_incorrect_stable_box_position_rejected(self):
        self.record['initial_rows'] += 1
        with self.assertRaises(ValueError):
            normalize_upper(self.source, self.record)

    def test_box_content_is_independently_checked(self):
        self.source['models'][0]['problem']['a'][8] = .5
        with self.assertRaises(ValueError):
            normalize_upper(self.source, self.record)

    def test_native_dual_length_must_match_physical_rows(self):
        self.record['raw']['backend']['dual'].pop()
        with self.assertRaises(ValueError):
            normalize_upper(self.source, self.record)

    def test_sparse_rows_do_not_silently_use_an_extra_box(self):
        self.record['raw']['rows'] = [164]
        with self.assertRaises(ValueError):
            normalize_upper(self.source, self.record)

    def test_only_direction_identity_and_constants_leave_reader(self):
        q = dict(leaf=0, revision=0, q=[1., 0.], constant_exact='0', constant_interval=[0., 0.], dual=[9.], point_exact=['1'], owner=7)
        source = dict(generation=1, observed=1., now=1., deadline=1.05, models=[dict(id=0, axis=0, key=[0, 0, 0, 0], revision=0, problem=dict(), point=[1.])],
                      groups=[dict(axis=0, cohort='x', context=[], members=[0], queries=[q])])
        d = directions(source); self.assertEqual(set(d['models'][0]), {'id', 'axis', 'leaf', 'revision'})
        self.assertEqual(set(d['groups'][0]['queries'][0]), {'leaf', 'revision', 'q', 'constant_exact', 'constant_interval'})


if __name__ == '__main__':
    unittest.main()
