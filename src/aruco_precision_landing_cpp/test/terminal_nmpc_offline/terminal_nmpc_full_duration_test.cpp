// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include "terminal_nmpc_full_duration.hpp"
#include "terminal_nmpc_snapshot.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
TerminalSolveRequest fixed_request(
  const TerminalOfflineScenarioConfig & c, const TerminalNominalState & x,
  const TerminalNominalControl & u, int cycle)
{
  auto r = terminal_nmpc_replay::make_request(c, x, u, cycle);
  r.fixed_terminal_time_s = c.epoch_origin_s + 1.0;
  return r;
}

TerminalNominalState advance(const TerminalNominalState & x,
  const TerminalNominalControl & u, const TerminalNominalParameters & p)
{
  auto current = x;
  for (int j = 0; j < 10; ++j) {
    TerminalNominalState next;
    std::string reason;
    if (!TerminalContinuousPlant::step(current, u, p, .005, &next, &reason)) {
      throw std::runtime_error(reason);
    }
    current = next;
  }
  return current;
}

void save_solve(const std::string & name, const TerminalSolveRequest & request,
  const TerminalSolveResult & result)
{
  terminal_nmpc_replay::write_result_json(name + ".json", result);
  terminal_nmpc_replay::Snapshot snapshot;
  snapshot.request = request;
  snapshot.initialization_available = !result.attempts.empty();
  if (!result.attempts.empty()) {snapshot.initialization = result.attempts.front().initial;}
  terminal_nmpc_replay::write_snapshot_json(name + "_request.json", snapshot);
}

void report(const TerminalFullDurationResult & r)
{
  std::cout << "FULL_EPISODE " << r.scenario << ' ' << r.status << " completed=" <<
    r.completed_cycles << " executed_s=" << r.executed_duration_s << " reason=" <<
    r.failure_reason << std::endl;
}

TEST(TerminalShrinkingHorizonSolve, GridValidationAndLegacyEncodingDoNotSilentlyDropMode)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto valid = fixed_request(c, c.initial_state, c.initial_previous_control, 0);
  EXPECT_EQ(TerminalNmpcSolver::active_horizon_steps(valid), 20);
  ASSERT_TRUE(TerminalNmpcSolver::validate_request(valid));
  EXPECT_THROW(terminal_nmpc_replay::encode_request(valid), std::runtime_error);
  TerminalNmpcSolver solver;
  for (const double offset : {0.0, -.05, 1.05, .975, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    auto invalid = valid;
    invalid.fixed_terminal_time_s = c.epoch_origin_s + offset;
    const auto result = solver.solve(invalid);
    EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kInvalidInput) << offset;
    EXPECT_FALSE(result.solver_called);
    EXPECT_FALSE(result.candidate);
    EXPECT_TRUE(result.attempts.empty());
  }
  auto one = fixed_request(c, c.initial_state, c.initial_previous_control, 19);
  EXPECT_EQ(TerminalNmpcSolver::active_horizon_steps(one), 1);
  one.trajectory.nodes[20].position_ned_m.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(TerminalNmpcSolver::validate_request(one));
}

TEST(TerminalShrinkingHorizonSolve, ExactWarmTailFreshCapsuleResetAndFailureClearHistory)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kTranslation);
  auto request = fixed_request(c, c.initial_state, c.initial_previous_control, 0);
  TerminalNmpcSolver solver;
  const auto first = solver.solve(request);
  save_solve("lifecycle_first", request, first);
  ASSERT_TRUE(first.candidate) << first.failure_reason;
  auto x = advance(request.x0, first.candidate->u[0], c.model);
  request = fixed_request(c, x, first.candidate->u[0], 1);
  TerminalBackendInitialization captured;
  const auto warm = solver.diagnose_once(request, TerminalDiagnosticInitialization::kExistingWarm,
    [&captured](const auto & initial) {captured = initial;});
  save_solve("lifecycle_warm", request, warm);
  ASSERT_TRUE(warm.candidate) << warm.failure_reason;
  EXPECT_TRUE(warm.warm_start_accepted);
  EXPECT_EQ(warm.candidate->active_steps, 19);
  ASSERT_EQ(captured.active_steps, 19);
  for (int k = 0; k < 19; ++k) {
    const auto expected = TerminalNominalModel::pack_control(first.candidate->u[k + 1]);
    for (int j = 0; j < 4; ++j) {EXPECT_DOUBLE_EQ(captured.u[k][j], expected[j]);}
  }
  for (const auto & event : warm.attempts.front().curvature_events) {
    EXPECT_TRUE(event.valid); EXPECT_EQ(event.active_steps, 19);
    EXPECT_EQ(event.reduced_before.size(), 76U * 76U);
  }
  TerminalNmpcSolver fresh;
  const auto cold = fresh.diagnose_once(request, TerminalDiagnosticInitialization::kResetCold);
  save_solve("lifecycle_cold", request, cold);
  ASSERT_TRUE(cold.candidate) << cold.failure_reason;
  const auto reset = fresh.diagnose_once(request, TerminalDiagnosticInitialization::kResetCold);
  save_solve("lifecycle_reset", request, reset);
  ASSERT_TRUE(reset.candidate) << reset.failure_reason;
  EXPECT_FALSE(cold.warm_start_accepted); EXPECT_FALSE(reset.warm_start_accepted);
  for (int k = 0; k < 19; ++k) {
    EXPECT_LE((TerminalNominalModel::pack_control(cold.candidate->u[k]) -
      TerminalNominalModel::pack_control(reset.candidate->u[k])).cwiseAbs().maxCoeff(), 1e-12);
  }
  x = advance(x, warm.candidate->u[0], c.model);
  request = fixed_request(c, x, warm.candidate->u[0], 2);
  const auto state_before = request.x0;
  const auto injected = solver.diagnose_curvature_failure(request);
  save_solve("lifecycle_injected", request, injected);
  EXPECT_FALSE(injected.candidate);
  EXPECT_NE(injected.semantic_status, TerminalSolveStatus::kValidatedCandidate);
  EXPECT_LE((request.x0.position_com_ned_m - state_before.position_com_ned_m).norm(), 0.0);
  const auto after = solver.solve(request);
  save_solve("lifecycle_after_failure", request, after);
  ASSERT_TRUE(after.candidate) << after.failure_reason;
  EXPECT_FALSE(after.warm_start_accepted);
  solver.reset();
  auto rolling = request; rolling.fixed_terminal_time_s.reset();
  const auto original_dimension = solver.solve(rolling);
  save_solve("lifecycle_return_n20", rolling, original_dimension);
  ASSERT_TRUE(original_dimension.candidate) << original_dimension.failure_reason;
  EXPECT_EQ(original_dimension.candidate->active_steps, 20);
  EXPECT_FALSE(original_dimension.warm_start_accepted);
}

TEST(TerminalShrinkingHorizonSolve, SingleIntervalTerminalAndUnusedTailAreUnambiguous)
{
  auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  c.initial_state.position_com_ned_m.z() += .025;
  c.initial_state.velocity_com_ned_mps.setZero();
  const auto request = fixed_request(c, c.initial_state, c.initial_previous_control, 19);
  TerminalNmpcSolver solver;
  const auto result = solver.solve(request);
  save_solve("single_interval", request, result);
  ASSERT_TRUE(result.candidate) << result.failure_reason;
  EXPECT_EQ(result.candidate->active_steps, 1);
  auto damaged = *result.candidate;
  damaged.z[20].state.position_com_ned_m.x() = std::numeric_limits<double>::quiet_NaN();
  const auto ignored_tail = TerminalNmpcSolver::validate_candidate_evidence(request, damaged, 0,
    result.kkt_residual_max, result.elapsed_s);
  EXPECT_EQ(ignored_tail.semantic_status, TerminalSolveStatus::kValidatedCandidate);
  damaged = *result.candidate;
  damaged.z[1].previous_control.collective_thrust_n += 1.0;
  const auto invalid_terminal = TerminalNmpcSolver::validate_candidate_evidence(request, damaged, 0,
    result.kkt_residual_max, result.elapsed_s);
  EXPECT_EQ(invalid_terminal.semantic_status, TerminalSolveStatus::kRejectedCandidate);
  EXPECT_FALSE(invalid_terminal.candidate);
  EXPECT_THROW(terminal_nmpc_replay::encode_candidate(*result.candidate), std::runtime_error);
}

TEST(TerminalFullDurationTest, FiveOriginalFeasibleScenesReachActualFixedTimeEnvelope)
{
  for (const auto id : {TerminalOfflineScenarioId::kStatic, TerminalOfflineScenarioId::kTranslation,
      TerminalOfflineScenarioId::kHeave, TerminalOfflineScenarioId::kRollPitch,
      TerminalOfflineScenarioId::kCombined})
  {
    const auto c = TerminalNmpcClosedLoop::reference_scenario(id);
    const auto r = TerminalNmpcFullDuration::run(c, c.name);
    report(r); SCOPED_TRACE(c.name);
    EXPECT_TRUE(r.success) << r.failure_reason;
    EXPECT_EQ(r.completed_cycles, 20);
    EXPECT_NEAR(r.executed_duration_s, 1.0, 1e-15);
    EXPECT_EQ(r.commands.size(), 20U);
    EXPECT_GE(r.minimum_raw_gap_m, 0.0);
    EXPECT_GE(r.minimum_interval_bound_m, 0.0);
    EXPECT_LE(r.maximum_constraint_violation, 1e-8);
    if (r.horizons.size() == 20) {
      for (int k = 0; k < 20; ++k) {EXPECT_EQ(r.horizons[k], 20 - k);}
    }
    EXPECT_TRUE(r.actual_terminal_valid);
  }
}

TEST(TerminalFullDurationTest, OriginalInfeasibleSceneHasNoBackendCommandOrPlantAdvance)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kInfeasible);
  const auto r = TerminalNmpcFullDuration::run(c, c.name);
  report(r);
  EXPECT_EQ(r.status, "INFEASIBLE_WITH_CERTIFICATE");
  EXPECT_EQ(r.backend_calls, 0);
  EXPECT_EQ(r.commands.size(), 0U);
  EXPECT_EQ(r.completed_cycles, 0);
  EXPECT_DOUBLE_EQ(r.executed_duration_s, 0.0);
  EXPECT_EQ(r.samples.size(), 1U);
  EXPECT_LE((r.actual_final_state.position_com_ned_m - c.initial_state.position_com_ned_m).norm(), 0.0);
}

TEST(TerminalFullDurationAblation, FourOriginalConfigsReportFullDurationActualOutcome)
{
  auto full = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kTranslation);
  full.name = "A-FULL";
  auto center = full; center.name = "A-CP"; center.variant = TerminalNmpcVariant::kCenterRelative;
  auto zoh = full; zoh.name = "A-PRED"; zoh.variant = TerminalNmpcVariant::kZeroOrderHoldPrediction;
  auto no_att = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kRollPitch);
  no_att.name = "A-ATT"; no_att.variant = TerminalNmpcVariant::kNoTerminalAttitude;
  for (const auto & c : {full, center, zoh, no_att}) {
    const auto r = TerminalNmpcFullDuration::run(c, c.name);
    report(r); SCOPED_TRACE(c.name);
    EXPECT_FALSE(r.solve_statuses.empty());
    EXPECT_FALSE(r.status.empty());
    EXPECT_TRUE(std::isfinite(r.executed_duration_s));
    if (c.variant == TerminalNmpcVariant::kFull) {EXPECT_TRUE(r.success) << r.failure_reason;}
    if (r.success) {
      EXPECT_EQ(r.completed_cycles, 20);
      EXPECT_TRUE(r.actual_terminal_valid);
      EXPECT_LE(r.maximum_constraint_violation, 1e-8);
    } else {
      EXPECT_FALSE(r.failure_reason.empty());
      EXPECT_LE(r.completed_cycles, 20);
    }
  }
}

TEST(TerminalShrinkingHorizonSolve, ModeAndTerminalTimeChangesInvalidateWarmHistory)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kTranslation);
  TerminalNmpcSolver solver;
  auto current = c.initial_state;
  auto previous = c.initial_previous_control;
  for (int cycle = 0; cycle < 3; ++cycle) {
    SCOPED_TRACE(cycle);
    auto request = terminal_nmpc_replay::make_request(c, current, previous, cycle);
    if (cycle == 0) {request.fixed_terminal_time_s = c.epoch_origin_s + 1.0;}
    if (cycle == 1) {request.fixed_terminal_time_s = c.epoch_origin_s + 1.05;}
    // cycle2保持null滚动模式；三次实际N均20，不能以resize或显式reset解释cold。
    ASSERT_TRUE(TerminalNmpcSolver::validate_request(request));
    ASSERT_EQ(TerminalNmpcSolver::active_horizon_steps(request), 20);
    const auto packed_previous = TerminalNominalModel::pack_control(previous);
    const auto result = solver.solve(request);
    const std::string name = cycle == 0 ? "mode_time_probe_seed" :
      (cycle == 1 ? "mode_time_probe_changed_t" : "mode_time_probe_rolling");
    save_solve(name, request, result);
    EXPECT_FALSE(result.warm_start_accepted);
    if (cycle > 0) {
      EXPECT_NE(result.warm_start_reason.find("horizon mode or fixed terminal time changed"), std::string::npos)
        << result.warm_start_reason;
    }
    ASSERT_EQ(result.attempts.size(), 1U);
    EXPECT_EQ(result.attempts.front().initialization, "RESET_COLD");
    EXPECT_FALSE(result.warm_attempt_raw_backend_status);
    const auto & initial = result.attempts.front().initial;
    ASSERT_EQ(initial.active_steps, 20);
    // 真实cold初值逐位等于本次实际previous_control；旧shifted primal及dual不得被消费。
    for (int k = 0; k < 20; ++k) {
      for (int j = 0; j < 4; ++j) {EXPECT_DOUBLE_EQ(initial.u[k][j], packed_previous[j]);}
      for (const double value : initial.pi[k]) {EXPECT_DOUBLE_EQ(value, 0.0);}
    }
    for (int k = 0; k <= 20; ++k) {
      for (const double value : initial.lam[k]) {EXPECT_DOUBLE_EQ(value, 0.0);}
    }
    ASSERT_EQ(result.semantic_status, TerminalSolveStatus::kValidatedCandidate) << result.failure_reason;
    ASSERT_TRUE(result.candidate);
    EXPECT_EQ(result.candidate->active_steps, 20);
    if (cycle < 2) {
      // 只以当前真实validated u0推进独立plant，构造相邻时间/序号且实际控制完全匹配的下一请求。
      previous = result.candidate->u.front();
      current = advance(current, previous, c.model);
    }
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
