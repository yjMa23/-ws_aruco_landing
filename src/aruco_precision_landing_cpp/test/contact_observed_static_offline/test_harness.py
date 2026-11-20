"""Generate the live task without compiling or running a full mission."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]


class ObservedHarnessTest(unittest.TestCase):
    def test_final_adapter_preserves_protected_parent_and_physical_chain(self):
        emitter = HERE / 'emit_observed_harness.py'
        self.assertTrue(emitter.is_file(), 'observed task adapter is missing')
        original = HERE.parent / 'contact_common_mission_offline/contact_common_mission_test.cpp'
        before = original.read_bytes()
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run([sys.executable, str(emitter), directory,
                            str(ROOT / 'build/contact_normal_slew_mpc_20261016/frozen_inputs.json')], check=True)
            generated = Path(directory) / 'observed_static_test.cpp'
            code = generated.read_text()
            self.assertEqual(original.read_bytes(), before)
            manifest = json.loads((Path(directory) / 'observed_harness_generation.json').read_text())
            self.assertEqual(manifest['generated_sha256'], hashlib.sha256(generated.read_bytes()).hexdigest())
            self.assertIn('contact_trace.step(x,cache,old,time,dt,adopted', code)
            self.assertNotIn('SOURCE_PROOF_NOT_REGISTERED', code)
            self.assertIn('proof_loader.verify(frame)', code)
            self.assertIn('warmup.observe(frame.at("observation"))', code)
            self.assertNotIn('advance(end,"SOURCE_WARMUP_HOLD")', code)
            self.assertIn('live_source.step(cycle,body->position_ned_m,body->velocity_ned_mps,journal,physical_refinement_requested)', code)
            entry = code[code.index('TEST(ObservedStaticMission, CausalDiagnostic)'):]
            self.assertNotIn('window_test::input', entry)
            self.assertIn('common_mission(0,3,{},0,ContactPredictionPurpose::kOfflineObservedBounded)', entry)
            self.assertIn('proof_loader.validator()', code)
            self.assertIn('proof_loader.continuous_validator()', code)
            self.assertIn('body_measurement(x,sample_omega,cache,c.model)', code)
            self.assertIn('strict_request.omega:contact_trace.measured_omega()', code)
            self.assertIn('strict_plant->commit', code)
            self.assertIn('by=="TERMINAL"&&terminal_count==0', code)
            self.assertIn('std::min(result_deadline,window_deadline)', code)
            self.assertLess(code.index('strict_plant->start()'), code.index('Source live_source(600.)'))
            self.assertLess(code.index('const double source_request_wall_time='),
                            code.index('const auto source_started='))
            self.assertIn('source_proof=proof_loader.release(source_proof,released,released)', code)
            self.assertIn('gate_wall_time', code)
            solver = (Path(directory) / 'terminal_nmpc_solver.cpp').read_text()
            self.assertTrue('!observed_static_offline::diagnostic_mode() && elapsed_s > kDevelopmentDeadlineS' in solver)
            self.assertIn('attempt.elapsed_s = std::chrono::duration<double>(stop - start).count()', solver)
            self.assertNotIn('constexpr bool zero_compute_delay_assumption=true', code)
            self.assertIn('TEST(ObservedStaticMission, Strict)', code)
            self.assertIn('mode)=="strict"', code)
            self.assertIn(' || elapsed_s > kDevelopmentDeadlineS',
                          (HERE.parent.parent / 'src/terminal_nmpc_solver.cpp').read_text())
            command = code[code.index('const auto postcapture_command='):code.index('for (int cycle = 0; cycle < 600')]
            hold = command[command.index('if(required_end-packet.origin_time_s>continuous.horizon())'):]
            hold = hold[:hold.index('source_use(*active_source_receipt,packet')]
            self.assertIn('if(strict_plant || postcapture_used_cache_hold || stopped', hold)
            self.assertLess(hold.index('if(!audit.at("valid").get<bool>())'),
                            hold.index('"kind","FINAL_PRELOAD_CACHE_HOLD"'))
            self.assertNotIn('adopt(', hold)
            self.assertIn('if(!postcapture_used_cache_hold){++continuation_commands;}', code)
            self.assertEqual(code.count('"kind","FINAL_PRELOAD_CACHE_HOLD_FINISH"'), 1)


if __name__ == '__main__':
    unittest.main()
