"""All owner intervals and unknown causal costs remain explicit."""
import copy
import unittest
from audit import costs


class Costs(unittest.TestCase):
    def trace(self):
        clocks=[dict(record='owner_clock',id=i,begin_ns=i*1000000,finish_ns=(i+10)*1000000)for i in range(12)]
        streams=[[dict(record='lower',phase_called=True,phase=dict(total_s=.001),total_s=.002),dict(record='group',math_ms=3.)]for _ in clocks];return clocks,streams

    def test_counterfactual_all_owner_costs_not_new_source_timing(self):
        raw,streams=self.trace();r=costs(raw,streams);self.assertEqual(len(r['owners']),12);self.assertTrue(r['free_work_is_counterfactual_not_new_runtime_or_lower_bound']);self.assertIsNone(r['new_full_transaction_core_ms']);self.assertIsNone(r['causal_initialization_reference_cap_updates_and_reacquisition_cost']);self.assertEqual(r['required_endpoint_certificates'],1100);self.assertEqual(r['required_coefficients'],1088);self.assertEqual(r['required_geometry_cells'],200);self.assertEqual(r['global_position_request_definitions'],24);self.assertTrue(r['request_definitions_are_not_native_calls']);self.assertEqual(r['required_gates']['complete_source_ms'],50)

    def test_missing_reordered_negative_or_inconsistent_clocks_fail(self):
        raw,streams=self.trace()
        for bad in (raw[:-1],list(reversed(raw))):
            with self.assertRaises(ValueError):costs(bad,streams)
        bad=copy.deepcopy(raw);bad[0]['finish_ns']=-1
        with self.assertRaises(ValueError):costs(bad,streams)
        bad=copy.deepcopy(streams);bad[0][0]['total_s']=.02
        with self.assertRaises(ValueError):costs(raw,bad)
