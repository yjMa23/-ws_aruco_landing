// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <iomanip>
#include <limits>
#include <vector>

#include "aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp"
#include "terminal_nmpc_snapshot.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{

void print_summary(const TerminalOfflineEpisodeResult & result)
{
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
    << result.scenario_name
    << " success=" << (result.success ? "true" : "false")
    << " cycles=" << result.completed_control_cycles
    << " min_gap=" << result.minimum_raw_gap_m
    << " max_violation=" << result.max_constraint_violation
    << " executed_duration_s=" << result.executed_duration_s
    << " actual_final_metrics_valid=" << result.actual_final_metrics_valid
    << " actual_final_xy=" << result.terminal_horizontal_error_m
    << " actual_final_gap=" << result.terminal_normal_gap_m
    << " actual_final_vn_abs=" << result.terminal_normal_speed_mps
    << " terminal_vt=" << result.terminal_tangential_speed_mps
    << " terminal_att=" << result.terminal_attitude_error_rad
    << " terminal_rate=" << result.terminal_angular_rate_error_radps
    << " max_J=" << result.max_impact_impulse_ns
    << " max_E=" << result.max_impact_energy_j
    << " max_vsep=" << result.max_separating_speed_mps
    << " solve_mean=" << result.solve_time_mean_s
    << " solve_p95=" << result.solve_time_p95_s
    << " solve_p99=" << result.solve_time_p99_s
    << " solve_max=" << result.solve_time_max_s
    << " warm=" << result.warm_start_accepted_count
    << " reset=" << result.warm_start_reset_count
    << " reason=" << result.failure_reason << "\n";
  std::cout << "  actual_final_state="
            << TerminalNominalModel::pack_state(result.actual_final_state).transpose() << '\n';
  {
    for (const auto & cycle : result.cycles) {
      std::cout
        << "  cycle=" << cycle.cycle_index
        << " semantic=" << TerminalNmpcSolver::status_string(cycle.solve_status)
        << " raw=" << (cycle.raw_backend_status ? std::to_string(*cycle.raw_backend_status) : "N/A")
        << " sqp=" << cycle.sqp_iterations
        << " kkt=" << cycle.kkt_max
        << " dyn=" << cycle.dynamics_defect
        << " path=" << cycle.min_path_margin
        << " terminal=" << cycle.min_terminal_margin
        << " warm=" << (cycle.warm_start_accepted ? "true" : "false")
        << " warm_raw=" << (cycle.warm_attempt_raw_backend_status ? std::to_string(*cycle.warm_attempt_raw_backend_status) : "N/A")
        << " control_applied=" << cycle.control_applied
        << " candidate=" << (cycle.validated_candidate ? "present" : "none")
        << " total_s=" << cycle.solve_time_s
        << " backend_s=" << cycle.backend_time_s
        << " predicted_terminal_valid=" << cycle.predicted_terminal_metrics_valid
        << " predicted_terminal_xy=" << cycle.predicted_terminal_horizontal_error_m
        << " predicted_terminal_gap=" << cycle.predicted_terminal_min_gap_m
        << " predicted_terminal_vn_abs=" << cycle.predicted_terminal_max_abs_normal_speed_mps
        << "\n";
      const auto json_vector = [](const auto & values) {
          std::cout << '[';
          bool first = true;
          for (double value : values) {
            if (!first) {std::cout << ',';} first = false; std::cout << value;
          }
          std::cout << ']';
        };
      // 精确区分新闭环第三请求、原固定request、实际plant末态和预测terminal。
      std::cout << "  plant_cycle_evidence={\"scenario\":\"" << result.scenario_name
        << "\",\"cycle\":" << cycle.cycle_index << ",\"state_before\":";
      json_vector(TerminalNominalModel::pack_state(cycle.state_before));
      std::cout << ",\"applied_control\":";
      if (cycle.control_applied) {json_vector(TerminalNominalModel::pack_control(cycle.applied_control));}
      else {std::cout << "null";}
      std::cout << ",\"state_after\":";
      if (cycle.state_after) {json_vector(TerminalNominalModel::pack_state(*cycle.state_after));}
      else {std::cout << "null";}
      std::cout << ",\"request_z0\":";
      if (!cycle.attempts.empty()) {json_vector(cycle.attempts.front().initial.z[0]);}
      else {std::cout << "null";}
      std::cout << ",\"predicted_terminal_state\":";
      if (cycle.validated_candidate) {json_vector(TerminalNominalModel::pack_state(cycle.validated_candidate->z.back().state));}
      else {std::cout << "null";}
      std::cout << "}\n";
      std::cout << "  backend_attempt_evidence={\"scenario\":" << std::quoted(result.scenario_name)
                << ",\"cycle\":" << cycle.cycle_index << ",\"attempts\":";
      terminal_nmpc_replay::write_backend_attempts_json(std::cout, cycle.attempts);
      std::cout << "}\n";
      for (std::size_t index = 0; index < cycle.attempts.size(); ++index) {
        const auto & attempt = cycle.attempts[index];
        std::cout << "    attempt=" << index << " init=" << attempt.initialization
                  << " raw=" << attempt.raw_status << " sqp=" << attempt.sqp_iterations
                  << " backend_s=" << attempt.elapsed_s << " residuals=";
        for (const double value : attempt.residuals) {std::cout << value << ',';}
        std::cout << " qp_status=" << attempt.qp_status << " qp_iter=" << attempt.qp_iterations
                  << " cost=" << attempt.evaluated_cost << '\n';
        for (const auto & row : attempt.statistics) {
          std::cout << "      sqp_statistics=";
          for (const double value : row) {std::cout << value << ',';}
          std::cout << '\n';
        }
      }
    }
  }
}

void expect_finite_summary(const TerminalOfflineEpisodeResult & result)
{
  EXPECT_TRUE(std::isfinite(result.max_constraint_violation));
  EXPECT_TRUE(std::isfinite(result.minimum_raw_gap_m));
  EXPECT_TRUE(std::isfinite(result.terminal_horizontal_error_m));
  EXPECT_TRUE(std::isfinite(result.terminal_normal_gap_m));
  EXPECT_TRUE(std::isfinite(result.terminal_normal_speed_mps));
  EXPECT_TRUE(std::isfinite(result.terminal_tangential_speed_mps));
  EXPECT_TRUE(std::isfinite(result.terminal_attitude_error_rad));
  EXPECT_TRUE(std::isfinite(result.terminal_angular_rate_error_radps));
  EXPECT_TRUE(std::isfinite(result.max_impact_impulse_ns));
  EXPECT_TRUE(std::isfinite(result.max_impact_energy_j));
  EXPECT_TRUE(std::isfinite(result.max_separating_speed_mps));
  EXPECT_TRUE(std::isfinite(result.solve_time_mean_s));
  EXPECT_TRUE(std::isfinite(result.solve_time_p95_s));
  EXPECT_TRUE(std::isfinite(result.solve_time_p99_s));
  EXPECT_TRUE(std::isfinite(result.solve_time_max_s));
}

// 核对每个实际应用控制与已验证解的一一对应，并独立重算最后一步；
// 失败 episode 也必须检查，不能因 reference promotion 门失败而跳过。
void expect_exact_plant_execution(
  const TerminalOfflineScenarioConfig & config, const TerminalOfflineEpisodeResult & result)
{
  auto state = config.initial_state;
  int applied_count = 0;
  for (const auto & cycle : result.cycles) {
    EXPECT_LE((TerminalNominalModel::pack_state(cycle.state_before) -
      TerminalNominalModel::pack_state(state)).cwiseAbs().maxCoeff(), 1e-12);
    if (!cycle.control_applied) {
      EXPECT_FALSE(cycle.state_after);
      EXPECT_FALSE(cycle.validated_candidate);
      EXPECT_NE(cycle.solve_status, TerminalSolveStatus::kValidatedCandidate);
      continue;
    }
    ASSERT_TRUE(cycle.validated_candidate);
    EXPECT_EQ(cycle.solve_status, TerminalSolveStatus::kValidatedCandidate);
    EXPECT_EQ(cycle.raw_backend_status, 0);
    EXPECT_EQ(TerminalNominalModel::pack_control(cycle.applied_control),
      TerminalNominalModel::pack_control(cycle.validated_candidate->u.front()));
    TerminalNominalState next;
    ASSERT_TRUE(TerminalNominalModel::rk4_step(
      state, cycle.applied_control, config.model, TerminalNominalModel::kNominalDtS, &next));
    ASSERT_TRUE(cycle.state_after);
    EXPECT_LE((TerminalNominalModel::pack_state(next) -
      TerminalNominalModel::pack_state(*cycle.state_after)).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_TRUE(cycle.predicted_terminal_metrics_valid);
    double backend_sum = 0.0;
    for (const auto & attempt : cycle.attempts) {backend_sum += attempt.elapsed_s;}
    EXPECT_DOUBLE_EQ(cycle.backend_time_s, backend_sum);
    EXPECT_GE(cycle.solve_time_s, backend_sum);
    state = next;
    ++applied_count;
  }
  EXPECT_EQ(result.completed_control_cycles, applied_count);
  EXPECT_DOUBLE_EQ(result.executed_duration_s,
    applied_count * TerminalNominalModel::kNominalDtS);
  EXPECT_LE((TerminalNominalModel::pack_state(state) -
    TerminalNominalModel::pack_state(result.actual_final_state)).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_TRUE(result.actual_final_metrics_valid);
}

TEST(TerminalNmpcClosedLoopTest, AllFeasibleReferenceScenariosPassNominalOfflineGates)
{
  const std::vector<TerminalOfflineScenarioId> scenarios{
    TerminalOfflineScenarioId::kStatic,
    TerminalOfflineScenarioId::kTranslation,
    TerminalOfflineScenarioId::kHeave,
    TerminalOfflineScenarioId::kRollPitch,
    TerminalOfflineScenarioId::kCombined};

  for (const auto scenario : scenarios) {
    const auto config = TerminalNmpcClosedLoop::reference_scenario(scenario);
    const auto result = TerminalNmpcClosedLoop::run(config);
    print_summary(result);
    SCOPED_TRACE(result.scenario_name);
    expect_exact_plant_execution(config, result);
    if (!result.success) {
      ADD_FAILURE() << result.failure_reason;
      continue;
    }
    EXPECT_EQ(result.completed_control_cycles, config.control_cycles);
    EXPECT_GE(result.minimum_raw_gap_m, 0.0);
    EXPECT_LE(result.max_constraint_violation, 1e-8);
    EXPECT_LT(result.solve_time_max_s, 1.0);
    EXPECT_GE(result.warm_start_reset_count, 1);
    EXPECT_EQ(
      result.warm_start_accepted_count + result.warm_start_reset_count,
      config.control_cycles);
    expect_finite_summary(result);
    EXPECT_EQ(result.cycles.size(), static_cast<std::size_t>(config.control_cycles));
    for (const auto & cycle : result.cycles) {
      EXPECT_EQ(cycle.solve_status, TerminalSolveStatus::kValidatedCandidate);
      EXPECT_EQ(cycle.raw_backend_status, 0);
      EXPECT_LE(cycle.kkt_max, 1e-7);
      EXPECT_LE(cycle.dynamics_defect, 1e-8);
      EXPECT_GE(cycle.min_path_margin, -1e-8);
      EXPECT_GE(cycle.min_terminal_margin, -1e-8);
      EXPECT_LE(cycle.quaternion_norm_error, 1e-8);
    }
  }
}

TEST(TerminalNmpcClosedLoopTest, InfeasibleEpisodeTerminatesWithoutFakeCommand)
{
  const auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kInfeasible);
  const auto result = TerminalNmpcClosedLoop::run(config);
  print_summary(result);
  ASSERT_TRUE(result.success) << result.failure_reason;
  ASSERT_EQ(result.cycles.size(), 1U);
  EXPECT_EQ(
    result.cycles.front().solve_status,
    TerminalSolveStatus::kInfeasibleWithCertificate);
  EXPECT_FALSE(result.cycles.front().raw_backend_status.has_value());
  EXPECT_TRUE(result.cycles.front().attempts.empty());
  EXPECT_EQ(result.completed_control_cycles, 0);
  expect_exact_plant_execution(config, result);
  EXPECT_FALSE(result.cycles.front().control_applied);
  EXPECT_FALSE(result.cycles.front().validated_candidate);
}

TEST(TerminalNmpcClosedLoopTest, DeterministicReplayMatchesAppliedControls)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kTranslation);
  config.control_cycles = 3;
  const auto first = TerminalNmpcClosedLoop::run(config);
  const auto second = TerminalNmpcClosedLoop::run(config);
  ASSERT_TRUE(first.success) << first.failure_reason;
  ASSERT_TRUE(second.success) << second.failure_reason;
  ASSERT_EQ(first.cycles.size(), second.cycles.size());

  for (std::size_t index = 0; index < first.cycles.size(); ++index) {
    const auto lhs =
      TerminalNominalModel::pack_control(first.cycles[index].applied_control);
    const auto rhs =
      TerminalNominalModel::pack_control(second.cycles[index].applied_control);
    EXPECT_LE((lhs - rhs).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_EQ(first.cycles[index].solve_status, second.cycles[index].solve_status);
    EXPECT_EQ(
      first.cycles[index].raw_backend_status,
      second.cycles[index].raw_backend_status);
  }
  EXPECT_NEAR(first.minimum_raw_gap_m, second.minimum_raw_gap_m, 1e-12);
  EXPECT_NEAR(first.terminal_horizontal_error_m, second.terminal_horizontal_error_m, 1e-12);
}

TEST(TerminalNmpcClosedLoopTest, AblationSwitchesAreFiniteOrExplicitlyFail)
{
  auto full =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kTranslation);
  full.control_cycles = 2;

  auto center = full;
  center.name = "A-CP";
  center.variant = TerminalNmpcVariant::kCenterRelative;

  auto zoh = full;
  zoh.name = "A-PRED";
  zoh.variant = TerminalNmpcVariant::kZeroOrderHoldPrediction;

  auto no_att =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kRollPitch);
  no_att.name = "A-ATT";
  no_att.variant = TerminalNmpcVariant::kNoTerminalAttitude;
  no_att.control_cycles = 2;

  const auto full_result = TerminalNmpcClosedLoop::run(full);
  const auto center_result = TerminalNmpcClosedLoop::run(center);
  const auto zoh_result = TerminalNmpcClosedLoop::run(zoh);
  const auto no_att_result = TerminalNmpcClosedLoop::run(no_att);

  print_summary(full_result);
  print_summary(center_result);
  print_summary(zoh_result);
  print_summary(no_att_result);
  expect_exact_plant_execution(full, full_result);
  expect_exact_plant_execution(center, center_result);
  expect_exact_plant_execution(zoh, zoh_result);
  expect_exact_plant_execution(no_att, no_att_result);

  ASSERT_TRUE(full_result.success) << full_result.failure_reason;
  for (const auto * result : {&center_result, &zoh_result, &no_att_result}) {
    ASSERT_FALSE(result->cycles.empty());
    if (result->success) {
      expect_finite_summary(*result);
      for (const auto & cycle : result->cycles) {
        EXPECT_EQ(cycle.solve_status, TerminalSolveStatus::kValidatedCandidate);
      }
    } else {
      EXPECT_NE(
        result->cycles.back().solve_status,
        TerminalSolveStatus::kValidatedCandidate);
    }
  }

  // Sanity only: each switch must affect the intended numerical channel. No claim that
  // P-FULL is better is made from these two-cycle development cases.
  ASSERT_TRUE(center_result.success) << center_result.failure_reason;
  ASSERT_TRUE(no_att_result.success) << no_att_result.failure_reason;
  EXPECT_GT(
    std::abs(
      center_result.cycles.front().total_cost -
      full_result.cycles.front().total_cost),
    1e-10);
  if (zoh_result.success) {
    EXPECT_GT(
      std::abs(
        zoh_result.cycles.front().total_cost -
        full_result.cycles.front().total_cost),
      1e-10);
  } else {
    // A-PRED允许明确失败；不能假定失败必在首周期，或将首周期raw0改判成失败。
    EXPECT_NE(zoh_result.cycles.back().solve_status, TerminalSolveStatus::kValidatedCandidate);
    EXPECT_FALSE(zoh_result.cycles.back().validated_candidate);
    EXPECT_FALSE(zoh_result.cycles.back().control_applied);
    if (zoh_result.cycles.front().validated_candidate) {
      EXPECT_GT(std::abs(zoh_result.cycles.front().total_cost -
        full_result.cycles.front().total_cost), 1e-10);
    } else {
      EXPECT_NE(zoh_result.cycles.front().solve_status, full_result.cycles.front().solve_status);
    }
  }
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
