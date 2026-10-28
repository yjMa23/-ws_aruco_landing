"""独立读者必须拒绝状态重置、虚假机体输入和伪造命令资格。"""
import unittest
import tempfile
from pathlib import Path
import numpy as np
from evaluate_static import check_frame, check_step, require_diagnostic_prefix, command_stages, nmpc_statistics


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        self.x = np.array([.04, -.025, -5., 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.])
        self.u = np.array([14.715, 0., 0., 0.])
        self.p = np.zeros(33)
        self.p[:2] = [1.5, 9.81]
        self.p[8:11] = [.01, -.02, .03]
        self.frame = dict(plant_state=self.x[:10].tolist(), actual_previous=self.u.tolist(),
                          body_position=(self.x[:3] - self.p[8:11]).tolist(),
                          body_velocity=[0., 0., 0.], request_model_time=1000.,
                          return_model_time=1000., compute_wallclock_s=.08)
        self.row = dict(a=1000., b=1000.001, ok=True, failure="",
                        before_rate_adoption=self.x.tolist(), x=self.x.tolist(),
                        next=self.x.tolist(), u=self.u.tolist(), old=self.u.tolist(),
                        pre_contacted=False, next_contacted=False, first=False,
                        adoption=1, cache_time=999.996)

    def test_current_body_matches_plant(self):
        check_frame(self.frame, self.x, self.u, self.p, 1000.)

    def test_scripted_body_rejected(self):
        self.frame["body_position"][0] += .1
        with self.assertRaises(AssertionError):
            check_frame(self.frame, self.x, self.u, self.p, 1000.)

    def test_model_time_cannot_advance_during_diagnostic_compute(self):
        self.frame["return_model_time"] += .08
        with self.assertRaises(AssertionError):
            check_frame(self.frame, self.x, self.u, self.p, 1000.)

    def test_hover_step_and_actual_previous(self):
        check_step(self.row, self.x, self.u, self.u, self.p, 1000., 1, 999.996)

    def test_reset_state_rejected(self):
        self.row["next"][2] += .01
        with self.assertRaises(AssertionError):
            check_step(self.row, self.x, self.u, self.u, self.p, 1000., 1, 999.996)

    def test_wrong_previous_rejected(self):
        self.row["old"][0] += 1.
        with self.assertRaises(AssertionError):
            check_step(self.row, self.x, self.u, self.u, self.p, 1000., 1, 999.996)

    def test_unexecuted_chain_cannot_claim_qualification(self):
        result = dict(zero_compute_delay_assumption=True, qualified_command_adopted_count=1,
                      terminal_commands=0, consumer_chain_executed=False,
                      diagnostic_command_applied_count=0)
        with self.assertRaises(AssertionError):
            require_diagnostic_prefix(result)

    def test_hold_must_use_the_actual_adopted_command(self):
        events = [dict(kind="ADOPT", time=1000., sequence=2, producer="NATIVE_POSITION",
                       previous=self.u.tolist(), u=self.u.tolist()),
                  dict(kind="ACTUAL_HOLD_BEGIN", stage=1, time=1000., end=1000.05,
                       adoption=2, cache_time=1000., u=self.u.tolist(), previous=self.u.tolist()),
                  dict(kind="ACTUAL_HOLD_END", stage=1, time=1000.05, adoption=2)]
        stages, adopted = command_stages(events, self.u, self.u, 1, 999.996)
        self.assertEqual(len(stages), 1)
        self.assertEqual(len(adopted), 1)
        events[1]["u"][0] += 1.
        with self.assertRaises(AssertionError):
            command_stages(events, self.u, self.u, 1, 999.996)

    def test_native_commands_do_not_imply_nmpc_was_requested(self):
        with tempfile.TemporaryDirectory() as directory:
            (Path(directory) / "runner_result.json").write_text("{}")
            result = nmpc_statistics(Path(directory), [dict(kind="ADOPT", producer="NATIVE_POSITION")],
                                     dict(plan_count=0, terminal_commands=0))
        self.assertEqual(result["status"], "NOT_REACHED")
        self.assertEqual(result["count"], 0)
        for key in ("mean_ms", "p95_ms", "p99_ms", "max_ms"):
            self.assertIsNone(result[key])

    def test_request_or_result_file_prevents_false_zero_from_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            case = Path(directory)
            for suffix in ("request", "result"):
                with self.subTest(suffix=suffix):
                    path = case / ("method_3_scene_0_tick_100_attempt_0_" + suffix + ".json")
                    path.write_text("{}")
                    result = nmpc_statistics(case, [], dict(plan_count=0, terminal_commands=0))
                    self.assertEqual(result["status"], "REQUIRES_REQUEST_RESULT_READER")
                    self.assertIsNone(result["count"])
                    path.unlink()

    def test_request_event_prevents_false_zero_without_export_files(self):
        with tempfile.TemporaryDirectory() as directory:
            for event in (dict(kind="PLAN", attempts=1), dict(kind="ADOPT", producer="TERMINAL"),
                          dict(kind="CONTROL_PERIOD", terminal=True)):
                with self.subTest(event=event):
                    result = nmpc_statistics(Path(directory), [event], dict(plan_count=0, terminal_commands=0))
                    self.assertEqual(result["status"], "REQUIRES_REQUEST_RESULT_READER")
                    self.assertIsNone(result["count"])


if __name__ == "__main__":
    unittest.main()
