"""Only generate text: entry policy must not silently retain the old reached gate."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]

class EntryInformationHarnessTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=tempfile.TemporaryDirectory()
        subprocess.run([sys.executable,str(HERE/'emit_observed_harness.py'),cls.directory.name,
                        str(ROOT/'build/contact_normal_slew_mpc_20261016/frozen_inputs.json')],check=True)
        cls.code=(Path(cls.directory.name)/'observed_static_test.cpp').read_text()

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def test_policy_identity_and_actual_anchor_replace_first_reached(self):
        self.assertIn('entry_information_policy',self.code)
        self.assertIn('observed_entry_information_v1',self.code)
        self.assertIn('ENTRY_INFORMATION',self.code)
        self.assertIn('entry_anchor_matches',self.code)
        self.assertNotIn('PREVIOUSLY_COMMITTED_TEST_HEIGHT',self.code)

    def test_floor_commit_requests_only_the_existing_refinement_flag(self):
        self.assertIn('physical_refinement_requested=live_proposed_approach&&proposed_approach.reached()',self.code)
        self.assertIn('journal,physical_refinement_requested)',self.code)

    def test_quality_does_not_replace_real_pending_and_original_search_limits(self):
        self.assertIn('entry_policy_search',self.code)
        self.assertIn('entry_pending_time',self.code)
        self.assertIn('maximum_opportunity_attempts=2',self.code)
        self.assertIn('UNQUALIFIED_HANDOVER_HOLD',self.code)
        self.assertIn('SAFE_ABORT_NOT_RECOVERY',self.code)

    def test_continuity_is_pinned_only_after_actual_adoption_and_keeps_fresh_entry(self):
        self.assertIn('certified_forecast_continuity_v1',self.code)
        self.assertIn('certified_forecast_source_use_v1',self.code)
        self.assertIn('pinned_source_receipt',self.code)
        self.assertIn('proof_loader.authorize_continuity(source_proof)',self.code)
        actual=self.code.index('adopt(*result.command,"TERMINAL")')
        pin=self.code.index('proof_loader.pin(',actual)
        self.assertLess(actual,pin)
        self.assertIn('SOURCE_USE',self.code)
        self.assertIn('PINNED_COMMIT',self.code)
        self.assertIn('LATEST_POSTCAPTURE',self.code)
        self.assertIn('ConsumerProfile::kCertifiedHorizon',self.code)
        self.assertIn('10*(source_cycle-source_tick)+point',self.code)
        self.assertIn('std::max(time+hold,*capture_deadline+.9)',self.code)
        self.assertIn('entry_information(data,1030.',self.code)
        self.assertIn('ContactObservedClockGrid{1000.,static_cast<std::uint64_t>(cycle),static_cast<std::uint64_t>(cycle)}',self.code)
        self.assertIn('auto request = data;',self.code)

    def test_rates_event_records_the_single_actual_refresh_input(self):
        refresh=self.code[self.code.index('  const auto refresh ='):self.code.index('  for (int cycle =')]
        self.assertIn('BODY_RATES_FEEDBACK',refresh)
        self.assertIn('observed_body_rates_feedback_v1',refresh)
        self.assertEqual(refresh.count('owner.observe_feedback('),1)
        self.assertIn('owner.observe_feedback(actual_feedback,clock)',refresh)
        self.assertIn('if (live_proposed_approach&&!position)',refresh)
        self.assertIn('"feedback",',refresh)
        self.assertIn('"clock",ownership_clock_record(clock)',refresh)
        for key in ['owner_before','owner_after','request_generation','observed_mode',
                    'terminal_output_eligible','cache_time','adoption_sequence','producer','task_generation']:
            self.assertIn('"'+key+'"',refresh)
        self.assertLess(refresh.index('owner.observe_feedback('),refresh.index('BODY_RATES_FEEDBACK'))
        self.assertLess(refresh.index('BODY_RATES_FEEDBACK'),refresh.index('ASSERT_TRUE(feedback_accepted)'))
        self.assertIn('refresh(now,!body_feedback,entered && !recovering,cycle)',self.code)

    def test_handover_hold_records_actual_cache_without_using_first_bound_command(self):
        hold=self.code[self.code.index('"kind","HANDOVER_HOLD"'):self.code.index('"kind","HANDOVER_HOLD"')+1100]
        for key in ['cache','old','state','producer','cache_time','adoption_sequence','request_generation']:
            self.assertIn('"'+key+'"',hold)
        self.assertIn('TerminalNominalModel::pack_control(cache)',hold)
        self.assertNotIn('*result.command',hold)
        self.assertIn('"Source_or_Proposed_path_qualified",false',hold)

    def test_endpoint_results_use_actual_forecast_even_when_current_source_is_h0(self):
        endpoints=self.code[self.code.index('\\"kind\\":\\"OBSERVED_ENDPOINT_RESULTS\\"'):
                            self.code.index('      if (continued || kBoundedCommonSearch)')]
        self.assertIn('j=1;j<f.request.trajectory.node_times_s.size();++j',endpoints)
        self.assertIn('f.request.trajectory.epoch_origin_s+f.request.trajectory.node_times_s[j]',endpoints)
        self.assertNotIn('data.terminal_times_s',endpoints)
        self.assertIn('result.attempts.begin()',endpoints)
        self.assertIn('request.terminal_times_s.begin()',endpoints)

    def test_plan_records_original_request_generation_separately_from_state_after(self):
        plan=self.code[self.code.index('\\"kind\\":\\"PLAN\\"'):
                       self.code.index('\\"kind\\":\\"OBSERVED_ENDPOINT_RESULTS\\"')]
        self.assertIn('\\"generation_at_request\\":',plan)
        self.assertIn('f.initial.expected_generation',plan)
        generation = '\\"generation\\":" << task.generation()'
        self.assertIn(generation,plan.split('if (continued) {',1)[0])
        self.assertEqual(plan.count(generation),1)

if __name__=='__main__':unittest.main()
