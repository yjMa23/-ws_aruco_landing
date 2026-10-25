"""Original owner identity binding, including pruned/nonconsecutive leaf ids."""
from copy import deepcopy
import unittest
from prepare import bind, COUNTS


def fixture():
    data = dict(origin=1009.65, axes=[]); metadata = []; serial = 0
    for axis, count in enumerate(COUNTS):
        leaves = [9, 13, 19, 31, 88, 186] if count == 3 else [9]
        models = []
        for leaf in leaves:
            models.append(dict(id=serial, axis=axis, key=[0, axis, 0, leaf])); serial += 1
        data['axes'].append(dict(axis=axis, observed=1009.65, models=models))
        for owner in range(count):
            # 故意不采用当前活跃列表取模；绑定必须服从原owner元数据。
            assigned = [leaves[i] for i in range(len(leaves)) if (i+1) % count == owner]
            metadata.append(dict(axis=axis, owner_index=owner, owner_count=count, assigned=assigned, population=leaves, origin=1009.65, observed=1009.65, samples=171))
    return data, metadata


class Partition(unittest.TestCase):
    def test_original_assigned_not_modulo_active_list(self):
        data, owners = fixture(); mapped = bind(data, owners)
        self.assertEqual(len(mapped), 12); self.assertEqual(sum(len(x['model_ids']) for x in mapped), 21)
        self.assertEqual(mapped[2]['original_leaf_ids'], [19, 186]); self.assertEqual(mapped[2]['model_ids'], [4, 7])

    def test_input_owner_order_does_not_change_canonical_partition(self):
        data, owners = fixture(); self.assertEqual(bind(data, owners), bind(data, list(reversed(owners))))

    def test_missing_duplicate_wrong_count_and_axis_rejected(self):
        for kind in ('missing', 'duplicate', 'count', 'axis'):
            data, owners = fixture()
            if kind == 'missing': owners.pop()
            if kind == 'duplicate': owners[-1] = owners[-2]
            if kind == 'count': owners[0]['owner_count'] = 3
            if kind == 'axis': owners[0]['axis'] = 6
            with self.assertRaises(ValueError, msg=kind): bind(data, owners)

    def test_duplicate_or_missing_leaf_assignment_rejected(self):
        for kind in ('duplicate', 'missing', 'unknown', 'badtype'):
            data, owners = fixture()
            if kind == 'duplicate': owners[2]['assigned'] += owners[3]['assigned'][:1]
            if kind == 'missing': owners[2]['assigned'].pop()
            if kind == 'unknown': owners[2]['assigned'].append(9999)
            if kind == 'badtype': owners[2]['assigned'][0] = True
            with self.assertRaises(ValueError, msg=kind): bind(data, owners)

    def test_population_cannot_drop_excluded_positions_or_differ_between_owners(self):
        data, owners = fixture(); owners[2]['population'] = owners[2]['population'][1:]
        with self.assertRaises(ValueError): bind(data, owners)

    def test_clock_sample_count_and_axis_order_rejected(self):
        for kind in ('origin', 'observed', 'samples', 'axis'):
            data, owners = fixture()
            if kind == 'axis': data['axes'][0]['axis'] = 1
            else: owners[2][kind] = 0
            with self.assertRaises(ValueError, msg=kind): bind(data, owners)

    def test_model_id_key_and_current_population_must_be_unique(self):
        for kind in ('id', 'key', 'generation', 'axis'):
            data, owners = fixture(); m = data['axes'][2]['models'][0]
            if kind == 'id': m['id'] = 0
            if kind == 'key': m['key'] = data['axes'][2]['models'][1]['key']
            if kind == 'generation': m['key'][2] = 1
            if kind == 'axis': m['axis'] = 4
            with self.assertRaises(ValueError, msg=kind): bind(data, owners)

    def test_no_numerical_archive_fields_leak_into_output(self):
        data, owners = fixture()
        for v in owners: v.update(point=[999.], weights=[-999.], cap=-1., basis=[42], current_upper=[0.])
        result = bind(data, owners)
        for v in result: self.assertEqual(set(v), {'axis', 'owner', 'count', 'original_leaf_ids', 'model_ids', 'population'})


if __name__ == '__main__':
    unittest.main()
