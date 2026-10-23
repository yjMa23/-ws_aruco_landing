"""Read-only census boundaries; never invoke the producer or solver."""
from fractions import Fraction as F
import unittest

import audit_joint_workload as a


class JointWorkloadTests(unittest.TestCase):
    def test_embedded_selfcheck(self):
        a.selftest()

    def test_json_values_keep_original_spacing_and_nested_fields(self):
        text='{"weights":[0, -0.0, 2e-10],"nested":{"q":[1,2]},"text":"not \\"q\\":[]"}'
        self.assertEqual(a.encoded_fields(text),{'weights':len('[0, -0.0, 2e-10]'),'q':5})

    def test_array_field_type_refused(self):
        with self.assertRaises(ValueError):a.encoded_fields('{"q":0}')

    def test_binary_identity_preserves_signed_zero(self):
        self.assertNotEqual(a.numeric([0.]),a.numeric([-0.]))

    def test_negative_weights_are_countable_without_clipping(self):
        values=[-2e-14,0.,-0.,1.]
        self.assertEqual(len(a.numeric(values)),32)
        self.assertEqual(sum(x!=0 for x in values),2)

    def test_nonfinite_and_boolean_refused(self):
        for value in(float('nan'),float('inf'),float('-inf'),True):
            with self.assertRaises(ValueError):a.numeric([value])

    def test_original_basis_mapping_and_slack_are_distinct(self):
        full=dict(basis=[0,-3,-5,-1,-2,-4],library_to_canonical=[8,2,6])
        slack=dict(basis=[0,-1,-5,-2,-3,-4],library_to_canonical=[8,2,6])
        self.assertEqual(a.face_rows(full,2),(6,8))
        self.assertEqual(a.face_rows(slack,2),(6,))

    def group(self,values):
        return a.owners({(0,):[dict(leaf=i,lo=F(lo),hi=F(hi))for i,(lo,hi)in enumerate(values)]},{0:set(range(len(values)))})

    def test_exact_fraction_strict_domination(self):
        r=self.group([('0','1/3'),('1/3','2/3'),('1/2','3/4')])
        self.assertEqual(r['candidate_owner_memberships'],2)
        self.assertEqual(r['groups_detail'][0]['candidate_owners'],[1,2])
        self.assertFalse(r['source_speedup_or_leaf_omission_authorized'])

    def test_equal_bounds_keep_all_owners(self):
        self.assertEqual(self.group([('1','1'),('1','1')])['candidate_owner_memberships'],2)

    def test_missing_duplicate_and_wrong_axis_coverage_rejected(self):
        for items in([dict(leaf=0,lo=F(0),hi=F(1))],
                     [dict(leaf=0,lo=F(0),hi=F(1))]*2,
                     [dict(leaf=0,lo=F(0),hi=F(1)),dict(leaf=2,lo=F(0),hi=F(1))]):
            with self.assertRaises(ValueError):a.owners({(0,):items},{0:{0,1}})

    def test_inverted_interval_rejected(self):
        with self.assertRaises(ValueError):self.group([('2','1')])

    def test_exact_comparison_has_no_float_tolerance(self):
        small=F(1,10**100)
        r=a.owners({(0,):[dict(leaf=0,lo=F(0),hi=F(1)),dict(leaf=1,lo=1+small,hi=F(2))]},{0:{0,1}})
        self.assertEqual(r['groups_detail'][0]['candidate_owners'],[1])


if __name__=='__main__':unittest.main()
