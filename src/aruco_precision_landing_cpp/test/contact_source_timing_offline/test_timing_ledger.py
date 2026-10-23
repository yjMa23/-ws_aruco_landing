import unittest
import numpy as np
from timing_ledger import parse_csv,stats,regime,validate_costs,FIELDS


def payload(n=601,replace=None):
    rows=['frame,'+','.join(FIELDS)]
    for k in range(n):rows.append(f'{k},0.000001,0.000002,0.000003,0.000004')
    if replace:rows[replace[0]+1]=replace[1]
    return ('\n'.join(rows)+'\n').encode()


class TimingGuards(unittest.TestCase):
    def test_full601_and_bad_final_identity_are_checked(self):
        self.assertEqual(parse_csv(payload()).shape,(601,4))
        for data in [payload(600),payload(602),payload(replace=(600,'599,0,0,0,0')),
                     payload(replace=(600,'600,0,0,0,nan'))]:
            with self.assertRaises(ValueError):parse_csv(data)

    def test_negative_nonfinite_and_nonmonotonic_rejected(self):
        for row in ['600,-1,0,0,0','600,0,inf,inf,inf','600,1,2,2,3','600,0,0,2,1']:
            with self.assertRaises(ValueError):parse_csv(payload(replace=(600,row)))

    def test_strict_deadline_boundary_and_linear_percentiles(self):
        v=stats([.049,.05,.051],True)
        self.assertEqual(v['above50ms'],1);self.assertAlmostEqual(v['p95_s'],.0509)
        self.assertAlmostEqual(stats([0,1,2,3])['p99_s'],2.97)
        self.assertEqual(stats([.05],True)['above50ms'],0)

    def test_parallel_and_reserved_seed_classification(self):
        self.assertEqual(regime('calibration',1,{1},1),'cohort_serial')
        self.assertEqual(regime('test',2,{2},3),'cohort_parallel_4')
        self.assertEqual(regime('test',3,{2},3),'cohort_serial_after_parallel')
        self.assertEqual(regime('test',4,{2},3),'cohort_serial_prefix')


if __name__=='__main__':unittest.main()
