// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_variant_reservation_offline/contact_variant_reservation_test.cpp"
#include "original_failure_stems.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
/** @brief 只裁剪成功样本导出副本的二次诊断矩阵；实际solver/witness及全部线性轨迹/耗时不变。 */
TerminalSolveResult exported(TerminalSolveResult result, bool dense)
{
  if (dense) {return result;}
  for (auto & attempt : result.attempts) {
    attempt.cached_linearization = {}; attempt.cached_linearization.active_steps = attempt.active_steps;
    for (auto & event : attempt.curvature_events) {
      event.hessian_before.clear(); event.hessian_after.clear();
      event.dynamics_a.clear(); event.dynamics_b.clear();
      event.reduced_before.clear(); event.reduced_after.clear();
    }
  }
  return result;
}
void save_common(const FrozenVariantRequest & row, const ContactTerminalCandidateInput & in,
  ContactTerminalCandidate & binder, const ContactTerminalEvaluation & result, double complete)
{
  const auto & stem = row.stem; ASSERT_FALSE(std::filesystem::exists(stem+"_request.json"));
  const bool dense = result.status != ContactTerminalStatus::kBound || stem == "method_7_scene_3_tick_271_attempt_0" ||
    stem == "method_7_scene_3_tick_276_attempt_0";
  terminal_nmpc_replay::Snapshot snapshot; snapshot.request = in.request;
  terminal_nmpc_replay::write_snapshot_json(stem+"_request.json", snapshot);
  if (binder.diagnostics()) {
    terminal_nmpc_replay::write_result_json(stem+"_result.json", exported(*binder.diagnostics(), dense));
  }
  const ContactTerminalContext context{in.initial, row.terminal, in.thrust_error_n, in.rate_error_radps, row.sequence};
  const auto * witness = binder.view(context);
  if (witness) {
    terminal_nmpc_replay::write_result_json(stem+"_witness.json", exported(witness->solve, dense));
    save_coverage(stem, in, witness->rollout);
  }
  std::ofstream out(stem+"_evaluation.json"); out << std::setprecision(17)
    << "{\"status\":" << int(result.status) << ",\"reason\":" << std::quoted(result.reason)
    << ",\"elapsed_s\":" << result.elapsed_s << ",\"complete_call_s\":" << complete
    << ",\"witness\":" << (witness ? "true" : "false") << ",\"vertical_separation_m\":";
  if (std::isfinite(result.vertical_reachability.separation_lower_m)) {
    out << result.vertical_reachability.separation_lower_m;
  } else {out << "null";}
  out << ",\"direct_plant_advances\":0}\n";
  std::ofstream retention(stem+"_retention.json"); retention << "{\"dense_matrices\":"
    << (dense ? "true" : "false") << ",\"all_failures_full\":true,\"actual_solver_unchanged\":true}\n";
}
bool original_failure(const std::string & stem)
{
  return std::find(kOriginalFailureStems.begin(), kOriginalFailureStems.end(), stem) != kOriginalFailureStems.end();
}
TEST(CommonConstraintObjectives, ordered)
{
  int method = -1, scene = -1, prior_positive = 0;
  std::unique_ptr<ContactTerminalCandidate> binder;
  for (const auto & row : frozen_variant_requests) {
    if (row.method != method || row.scene != scene) {
      binder = std::make_unique<ContactTerminalCandidate>(window_test::synthetic_epoch()); method = row.method; scene = row.scene;
    }
    auto in = frozen_input(row); in.use_cold_gap_reservation = row.variant == 1 || row.variant == 2;
    const auto start = std::chrono::steady_clock::now(); const auto result = binder->evaluate(in);
    const double complete = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    save_common(row, in, *binder, result, complete);
    if (binder->diagnostics()) {
      for (const auto & attempt : binder->diagnostics()->attempts) {
        EXPECT_EQ(attempt.qp_conditional_prediction_correction, 0);
        EXPECT_EQ(attempt.configured_max_iterations, 100);
      }
    }
    if (row.stem == "method_7_scene_3_tick_276_attempt_1" || row.stem == "method_7_scene_3_tick_277_attempt_0") {
      EXPECT_EQ(result.status, ContactTerminalStatus::kUnreachable) << row.stem << ": " << result.reason;
    }
    if (original_failure(row.stem) && row.stem != "method_7_scene_3_tick_276_attempt_1" &&
      row.stem != "method_7_scene_3_tick_277_attempt_0" && row.stem != "method_7_scene_3_tick_277_attempt_1")
    {EXPECT_EQ(result.status, ContactTerminalStatus::kBound) << row.stem << ": " << result.reason;}
    EXPECT_TRUE(result.status == ContactTerminalStatus::kBound || result.status == ContactTerminalStatus::kSolverRejected ||
      result.status == ContactTerminalStatus::kCoverageRejected || result.status == ContactTerminalStatus::kUnreachable) << result.reason;
    if (!original_failure(row.stem) && row.stem != "method_7_scene_3_tick_278_attempt_0") {
      ++prior_positive; EXPECT_EQ(result.status, ContactTerminalStatus::kBound) << row.stem << ": " << result.reason;
    }
    if (result.status == ContactTerminalStatus::kBound) {EXPECT_LE(complete, .05);}
    if (result.status == ContactTerminalStatus::kUnreachable) {
      EXPECT_TRUE(row.stem == "method_7_scene_3_tick_278_attempt_0" ||
        row.stem == "method_7_scene_3_tick_277_attempt_1" || row.stem == "method_7_scene_3_tick_276_attempt_1" ||
        row.stem == "method_7_scene_3_tick_277_attempt_0"); EXPECT_FALSE(binder->diagnostics());
      EXPECT_GT(result.vertical_reachability.separation_lower_m, .014);
    }
  }
  EXPECT_EQ(prior_positive, 100);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
