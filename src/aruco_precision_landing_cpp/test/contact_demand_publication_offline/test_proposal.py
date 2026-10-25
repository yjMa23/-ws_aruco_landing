"""Synthetic exact-certificate tests; never run the fixed193 candidate transaction."""
from copy import deepcopy
from pathlib import Path
import json
import os
import random
import subprocess
import tempfile
import unittest
from read_proposal import audit, certificate


def fixture(n=2, seeded=True, quartet=False):
    a = []; b = []
    if quartet:
        for row in ((-1, -1, -1), (-1, 1, 1), (1, -1, 1), (1, 1, -1)):
            a += list(row)+[0.]*(n-3); b.append(0.)
        a += [0.]*(n-1)+[1.]+[0.]*(n-1)+[-1.]; b += [1., 1.]
    else:
        for k in range(n):
            for sign in (1, -1):
                a += [2.*sign if j == k else 0. for j in range(n)]; b.append(0.)
    m = dict(id=10, axis=2, revision=9, problem=dict(columns=n, a=a, b=b))
    direction = [-1.]*3+[0.]*(n-3) if quartet else [1.]+[0.]*(n-1)
    q = lambda v: dict(leaf=0, revision=9, q=v, constant_interval=[0., 0.])
    weights = [1. if quartet else .5]+[0.]*(len(b)+2*n-1)
    discoveries = [dict(queries=[q(direction)], oracles=[dict(weights=weights, point=[0.]*n)])] if seeded else []
    rng = random.Random(193+n); proposals = [[q(direction)], [q([-v for v in direction])], [q([0.]*n)]]
    proposals += [[q([rng.uniform(-2., 2.) for _ in range(n)])] for _ in range(30)]
    return dict(synthetic=True, models=[m], discoveries=discoveries, proposals=proposals)


class Proposal(unittest.TestCase):
    def run_fixture(self, data):
        binary = Path(os.environ['DEMAND_PUBLICATION_BUILD'])/'demand_proposal_probe'
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder)/'synthetic.json'; source.write_text(json.dumps(data, allow_nan=False))
            result = subprocess.run([str(binary), str(source)], capture_output=True, text=True, timeout=3, check=True)
        return json.loads(result.stdout)

    def test_two_and_seven_dimensions_all_full_rhs_certificates(self):
        for n in (2, 7):
            data = fixture(n); result = self.run_fixture(data); self.assertEqual(audit(data, result)['certificates'], 33)
            self.assertEqual(result['results'][1]['proofs'][0]['rows'], [1]); self.assertEqual(result['results'][1]['proofs'][0]['signed_weights'], [-.5])

    def test_cold_unit_box_is_valid_and_not_nonempty(self):
        for n in (2, 7):
            data = fixture(n, seeded=False); result = self.run_fixture(data); audit(data, result)
            self.assertTrue(all(p['family'] == -1 for g in result['results'] for p in g['proofs']))
            self.assertEqual(result['synthetic_oracle_calls'], 0)

    def test_four_original_rows_complete_all_negative_mass(self):
        data = fixture(7, quartet=True); result = self.run_fixture(data); audit(data, result)
        proof = result['results'][1]['proofs'][0]; self.assertEqual(proof['rows'], [1, 2, 3]); self.assertEqual(proof['weights'], [1., 1., 1.])

    def test_tampered_bound_residual_row_and_weight_are_rejected(self):
        data = fixture(); result = self.run_fixture(data)
        for kind in ('bound', 'residual', 'row', 'negative', 'missing', 'revision'):
            altered = deepcopy(result); supplied = deepcopy(data); p = altered['results'][1]['proofs'][0]
            if kind == 'bound': p['upper'] = -1.
            if kind == 'residual': p['residual'][0] = [1., 2.]
            if kind == 'row': p['rows'][0] = 10000
            if kind == 'negative': p['weights'][0] = -.5
            if kind == 'missing': altered['results'].pop()
            if kind == 'revision': supplied['proposals'][1][0]['revision'] += 1
            with self.assertRaises(ValueError, msg=kind): audit(supplied, altered)

    def test_source_and_tight_claims_are_rejected(self):
        data = fixture(); result = self.run_fixture(data)
        for field in ('source_gate_pass', 'adoptable'):
            altered = deepcopy(result); altered[field] = True
            with self.assertRaises(ValueError): audit(data, altered)
        altered = deepcopy(result); altered['results'][0]['tight'] = True
        with self.assertRaises(ValueError): audit(data, altered)

    def test_signed_family_mass_and_shape_tampering_are_rejected(self):
        data = fixture(7, quartet=True); result = self.run_fixture(data)
        for kind in ('mass', 'shape'):
            altered = deepcopy(result); proof = altered['results'][1]['proofs'][0]
            if kind == 'mass': proof['signed_weights'][0] = 0.
            else: altered['families'][proof['family']]['axis'] = 4
            with self.assertRaises(ValueError, msg=kind): audit(data, altered)

    def test_original_rhs_and_box_residual_cannot_be_dropped(self):
        data = fixture(seeded=False); result = self.run_fixture(data); proof = result['results'][4]['proofs'][0]
        altered = deepcopy(proof); altered['residual'] = [[0., 0.]]*2
        with self.assertRaises(ValueError): certificate(data['models'][0], data['proposals'][4][0], altered)


if __name__ == '__main__':
    unittest.main()
