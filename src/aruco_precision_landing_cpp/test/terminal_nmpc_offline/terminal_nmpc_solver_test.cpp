// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <acados/utils/types.h>
#include <acados/ocp_nlp/ocp_nlp_constraints_bgh.h>
#include "acados_solver_terminal_landing.h"
#include <memory>

#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cmath>
#include <limits>
#include <functional>
#include <stdexcept>
#include "terminal_nmpc_snapshot.hpp"

#include "aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{

TerminalSolveRequest request_from_config(
  const TerminalOfflineScenarioConfig & config,
  const TerminalNominalState & state,
  const TerminalNominalControl & previous_control,
  int cycle,
  std::uint64_t epoch_override = 0)
{
  const std::uint64_t epoch = epoch_override == 0 ? config.epoch : epoch_override;
  const double t0 = static_cast<double>(cycle) * TerminalNominalModel::kNominalDtS;
  TerminalSolveRequest request;
  request.x0 = state;
  request.previous_control = previous_control;
  request.parameters = config.model;
  request.trajectory = TerminalSyntheticDeckTrajectory::generate(
    config.deck, t0, epoch, config.epoch_origin_s, config.name);
  request.variant = config.variant;
  request.expected_epoch = epoch;
  request.request_sequence = static_cast<std::uint64_t>(cycle + 1);
  request.request_time_s = config.epoch_origin_s + t0;
  return request;
}

TEST(TerminalSyntheticDeckTrajectoryTest, ExactGridAndRigidAttitudeRateAreValid)
{
  TerminalSyntheticDeckParameters parameters;
  parameters.motion = TerminalSyntheticDeckMotion::kCombined;
  parameters.translation_velocity_ned_mps = {0.1, -0.03, 0.0};
  parameters.heave_amplitude_m = 0.01;
  parameters.heave_angular_frequency_radps = 0.5;
  parameters.roll_amplitude_rad = 0.02;
  parameters.roll_angular_frequency_radps = 0.4;
  parameters.pitch_amplitude_rad = 0.015;
  parameters.pitch_angular_frequency_radps = 0.3;

  const auto trajectory =
    TerminalSyntheticDeckTrajectory::generate(parameters, 0.2, 7, 1000.0, "test");
  std::string reason;
  ASSERT_TRUE(TerminalSyntheticDeckTrajectory::validate(trajectory, 7, &reason)) << reason;
  ASSERT_EQ(trajectory.nodes.size(), 21U);
  ASSERT_EQ(trajectory.node_times_s.size(), 21U);
  EXPECT_NEAR(trajectory.node_times_s.front(), 0.2, 1e-14);
  EXPECT_NEAR(trajectory.node_times_s.back(), 1.2, 1e-14);

  for (const auto & node : trajectory.nodes) {
    EXPECT_NEAR(node.orientation_deck_up_to_ned.norm(), 1.0, 1e-12);
    EXPECT_TRUE(node.angular_velocity_deck_radps.allFinite());
  }
}

TEST(TerminalSyntheticDeckTrajectoryTest, InvalidEvidenceGridEpochAndQuaternionFailClosed)
{
  TerminalSyntheticDeckParameters parameters;
  auto trajectory =
    TerminalSyntheticDeckTrajectory::generate(parameters, 0.0, 9, 1000.0, "test");
  std::string reason;

  auto bad = trajectory;
  bad.known_synthetic = false;
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.provenance.clear();
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.prediction_contract = "ZOH";
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.nodes.pop_back();
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.node_times_s[4] += 1e-4;
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.source_time_s = bad.evaluation_time_s + 0.01;
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.source_time_s = bad.evaluation_time_s - 0.06;
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  bad = trajectory;
  bad.nodes[2].orientation_deck_up_to_ned =
    Eigen::Quaterniond{2.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(bad, 9, &reason));

  EXPECT_FALSE(TerminalSyntheticDeckTrajectory::validate(trajectory, 10, &reason));
}

TEST(TerminalNmpcSolverTest, InvalidRequestNeverCallsBackendOrReturnsCandidate)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto valid =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);

  auto expect_invalid = [](const TerminalSolveRequest & request) {
      TerminalNmpcSolver solver;
      const auto result = solver.solve(request);
      EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kInvalidInput)
        << result.failure_reason;
      EXPECT_FALSE(result.solver_called);
      EXPECT_FALSE(result.raw_backend_status.has_value());
      EXPECT_FALSE(result.candidate.has_value());
    };

  auto request = valid;
  request.x0.position_com_ned_m.x() = std::numeric_limits<double>::quiet_NaN();
  expect_invalid(request);

  request = valid;
  request.x0.orientation_body_frd_to_ned =
    Eigen::Quaterniond{2.0, 0.0, 0.0, 0.0};
  expect_invalid(request);

  request = valid;
  request.previous_control.collective_thrust_n = -1.0;
  expect_invalid(request);

  request = valid;
  request.parameters.evidence = "UNQUALIFIED";
  expect_invalid(request);

  request = valid;
  request.trajectory.provenance.clear();
  expect_invalid(request);

  request = valid;
  request.trajectory.prediction_contract = "ZOH";
  expect_invalid(request);

  request = valid;
  request.expected_epoch += 1;
  expect_invalid(request);

  request = valid;
  request.x0.position_com_ned_m.x() += 2.0;
  expect_invalid(request);
}

TEST(TerminalNmpcSolverTest, StaticAnalyticWitnessColdAndWarmSolveValidate)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  TerminalNmpcSolver solver;

  const auto request0 =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  const auto cold = solver.solve(request0);
  ASSERT_EQ(cold.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << cold.failure_reason;
  ASSERT_TRUE(cold.candidate.has_value());
  EXPECT_TRUE(cold.solver_called);
  EXPECT_FALSE(cold.warm_start_accepted);
  ASSERT_TRUE(cold.raw_backend_status.has_value());
  EXPECT_EQ(*cold.raw_backend_status, 0);
  EXPECT_LE(cold.kkt_residual_max, 1e-7);
  EXPECT_LE(cold.max_dynamics_defect, 1e-8);
  EXPECT_GE(cold.minimum_path_margin, -1e-8);
  EXPECT_GE(cold.minimum_terminal_margin, -1e-8);
  EXPECT_EQ(cold.negative_raw_gap_count, 0);

  TerminalNominalState next;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    config.initial_state, cold.candidate->u.front(), config.model,
    TerminalNominalModel::kNominalDtS, &next, &reason)) << reason;

  const auto request1 =
    request_from_config(config, next, cold.candidate->u.front(), 1);
  const auto warm = solver.solve(request1);
  ASSERT_EQ(warm.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << warm.failure_reason;
  ASSERT_TRUE(warm.candidate.has_value());
  EXPECT_TRUE(warm.warm_start_accepted);
  EXPECT_EQ(warm.negative_raw_gap_count, 0);
}

TEST(TerminalNmpcSolverTest, SuccessfulDiagnosticCaptureMatchesCandidateAndCacheTiming)
{
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto request = request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  TerminalNmpcSolver solver;
  const auto result = solver.solve(request);
  ASSERT_TRUE(result.candidate) << result.failure_reason;
  ASSERT_EQ(result.attempts.size(), 1U);
  const auto & attempt = result.attempts.front();
  EXPECT_FALSE(attempt.eval_residual_at_max_iter);
  EXPECT_EQ(attempt.configured_max_iterations, 100);
  EXPECT_EQ(attempt.cached_residual_iterate_index, attempt.sqp_iterations);
  EXPECT_EQ(attempt.final_output_iterate_index, attempt.sqp_iterations);
  EXPECT_TRUE(attempt.final_iterate_finite);
  EXPECT_LE(attempt.cumulative_request_elapsed_s, result.elapsed_s);
  int qp_sum = 0;
  for (std::size_t i = 1; i < attempt.statistics.size(); ++i) {
    qp_sum += static_cast<int>(attempt.statistics[i][6]);
  }
  EXPECT_EQ(attempt.qp_iterations_total, qp_sum);
  double cached_stat_norm = 0.0;
  for (std::size_t k = 0; k <= 20; ++k) {
    const auto state = TerminalNominalModel::pack_state(result.candidate->z[k].state);
    const auto memory = TerminalNominalModel::pack_control(result.candidate->z[k].previous_control);
    for (int i = 0; i < 10; ++i) {EXPECT_DOUBLE_EQ(attempt.final_iterate.z[k][i], state(i));}
    for (int i = 0; i < 4; ++i) {EXPECT_DOUBLE_EQ(attempt.final_iterate.z[k][10+i], memory(i));}
    EXPECT_EQ(attempt.final_iterate.submitted_runtime_parameters[k], attempt.initial.submitted_runtime_parameters[k]);
    const std::size_t dimension = k < 20 ? 18U : 14U;
    EXPECT_EQ(attempt.cached_linearization.stationarity[k].size(), dimension);
    EXPECT_EQ(attempt.cached_linearization.hessian_with_lm[k].size(), dimension * dimension);
    for (double value : attempt.cached_linearization.stationarity[k]) {
      cached_stat_norm = std::max(cached_stat_norm, std::abs(value));
    }
    for (double value : attempt.final_iterate.lam[k]) {EXPECT_TRUE(std::isfinite(value));}
    if (k < 20) {
      EXPECT_EQ(attempt.final_iterate.pi[k].size(), 14U);
      EXPECT_EQ(attempt.cached_linearization.dynamics_a[k].size(), 196U);
      EXPECT_EQ(attempt.cached_linearization.dynamics_b[k].size(), 56U);
    }
  }
  EXPECT_DOUBLE_EQ(cached_stat_norm, attempt.residuals[0]);
}

TEST(TerminalNmpcSolverTest, ColdReplayIsDeterministicAndWarmResetOnEpochChange)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kTranslation);
  const auto request =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);

  TerminalNmpcSolver solver_a;
  TerminalNmpcSolver solver_b;
  const auto first = solver_a.solve(request);
  const auto second = solver_b.solve(request);
  ASSERT_EQ(first.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << first.failure_reason;
  ASSERT_EQ(second.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << second.failure_reason;
  ASSERT_TRUE(first.candidate && second.candidate);

  const auto u_first = TerminalNominalModel::pack_control(first.candidate->u.front());
  const auto u_second = TerminalNominalModel::pack_control(second.candidate->u.front());
  EXPECT_LE((u_first - u_second).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_NEAR(first.candidate->total_cost, second.candidate->total_cost, 1e-12);

  TerminalNominalState next;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    config.initial_state, first.candidate->u.front(), config.model,
    TerminalNominalModel::kNominalDtS, &next, &reason)) << reason;

  auto changed_epoch =
    request_from_config(config, next, first.candidate->u.front(), 1, config.epoch + 1);
  const auto reset = solver_a.solve(changed_epoch);
  ASSERT_EQ(reset.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << reset.failure_reason;
  EXPECT_FALSE(reset.warm_start_accepted);
}

TEST(TerminalNmpcSolverTest, HeaveAdjacentWarmAndFreshColdHaveSameSolveSemantics)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kHeave);
  TerminalNmpcSolver warm_solver;
  const auto request0 =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  const auto first = warm_solver.solve(request0);
  const auto directory = std::filesystem::current_path() / ("heave_adjacent_" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  ASSERT_TRUE(std::filesystem::create_directory(directory));
  terminal_nmpc_replay::write_result_json(directory / "prefix.json", first);
  std::cout << "HEAVE_OWN_ADJACENT_EVIDENCE=" << directory << '\n';
  ASSERT_EQ(first.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << first.failure_reason;
  ASSERT_TRUE(first.candidate.has_value());

  TerminalNominalState next;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    config.initial_state, first.candidate->u.front(), config.model,
    TerminalNominalModel::kNominalDtS, &next, &reason)) << reason;
  const auto request1 = request_from_config(config, next, first.candidate->u.front(), 1);

  const auto warm = warm_solver.solve(request1);
  TerminalNmpcSolver cold_solver;
  const auto cold = cold_solver.solve(request1);
  terminal_nmpc_replay::write_result_json(directory / "warm.json", warm);
  terminal_nmpc_replay::write_result_json(directory / "fresh_cold.json", cold);
  ASSERT_FALSE(cold.attempts.empty());
  terminal_nmpc_replay::Snapshot snapshot;
  snapshot.request = request1; snapshot.prefix_requests.push_back(request0);
  snapshot.prefix_candidates.push_back(*first.candidate);
  snapshot.initialization = cold.attempts.front().initial;
  terminal_nmpc_replay::write_snapshot(directory / "own_adjacent.bin", snapshot);
  terminal_nmpc_replay::write_snapshot_json(directory / "own_adjacent.bin.json", snapshot);
  EXPECT_EQ(warm.semantic_status, cold.semantic_status)
    << "warm=" << TerminalNmpcSolver::status_string(warm.semantic_status)
    << " raw=" << (warm.raw_backend_status ? std::to_string(*warm.raw_backend_status) : "N/A")
    << " reason=" << warm.failure_reason
    << " cold=" << TerminalNmpcSolver::status_string(cold.semantic_status)
    << " raw=" << (cold.raw_backend_status ? std::to_string(*cold.raw_backend_status) : "N/A")
    << " reason=" << cold.failure_reason;
  EXPECT_EQ(warm.semantic_status, TerminalSolveStatus::kValidatedCandidate);
  EXPECT_EQ(cold.semantic_status, TerminalSolveStatus::kValidatedCandidate);
  EXPECT_TRUE(warm.candidate.has_value());
  EXPECT_TRUE(cold.candidate.has_value());
  if (warm.warm_attempt_raw_backend_status.has_value()) {
    EXPECT_FALSE(warm.warm_start_accepted);
    EXPECT_NE(*warm.warm_attempt_raw_backend_status, ACADOS_SUCCESS);
  } else {
    EXPECT_TRUE(warm.warm_start_accepted);
  }
}

#ifdef TERMINAL_HEAVE_SNAPSHOT_PATH
TEST(TerminalNmpcSolverTest, FrozenHeaveColdRequestRequiresActualValidatedCandidate)
{
  const auto snapshot = terminal_nmpc_replay::read_snapshot(TERMINAL_HEAVE_SNAPSHOT_PATH);
  const auto identity = terminal_nmpc_replay::encode(snapshot);
  TerminalNmpcSolver solver;
  const auto result = solver.solve(snapshot.request);
  EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kValidatedCandidate) << result.failure_reason;
  EXPECT_EQ(result.raw_backend_status, 0);
  EXPECT_TRUE(result.candidate.has_value());
  EXPECT_LE(result.kkt_residual_max, 1e-7);
  EXPECT_LE(result.elapsed_s, 1.);
  EXPECT_EQ(identity, terminal_nmpc_replay::encode(snapshot));
}
#endif

TEST(TerminalNmpcSolverTest, DeliberatelyInfeasibleCaseUsesIndependentCertificate)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kInfeasible);
  TerminalNmpcSolver solver;
  const auto request =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);

  const auto result = solver.solve(request);
  EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kInfeasibleWithCertificate)
    << result.failure_reason;
  EXPECT_FALSE(result.solver_called);
  EXPECT_FALSE(result.raw_backend_status.has_value());
  EXPECT_FALSE(result.candidate.has_value());
  EXPECT_NE(result.failure_reason.find("reachability certificate"), std::string::npos);
}

TEST(TerminalNmpcSolverTest, BackendFailureAndDeadlineSemanticsAreSeparated)
{
  EXPECT_EQ(
    TerminalNmpcSolver::classify_backend_failure(ACADOS_MAXITER),
    TerminalSolveStatus::kNotConverged);
  EXPECT_EQ(
    TerminalNmpcSolver::classify_backend_failure(ACADOS_MINSTEP),
    TerminalSolveStatus::kNotConverged);
  EXPECT_EQ(
    TerminalNmpcSolver::classify_backend_failure(ACADOS_QP_FAILURE),
    TerminalSolveStatus::kSolverFailure);

  EXPECT_FALSE(TerminalNmpcSolver::exceeds_offline_development_deadline(0.999));
  EXPECT_TRUE(TerminalNmpcSolver::exceeds_offline_development_deadline(1.001));
  EXPECT_TRUE(TerminalNmpcSolver::exceeds_offline_development_deadline(
    std::numeric_limits<double>::infinity()));
}

TEST(TerminalNmpcSolverTest, FailureStatusesNeverExposeCandidate)
{
  auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  TerminalNmpcSolver solver;

  auto request =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  request.previous_control.collective_thrust_n = -1.0;
  const auto invalid = solver.solve(request);
  EXPECT_NE(invalid.semantic_status, TerminalSolveStatus::kValidatedCandidate);
  EXPECT_FALSE(invalid.candidate.has_value());

  EXPECT_STREQ(
    TerminalNmpcSolver::status_string(TerminalSolveStatus::kNotConverged),
    "NOT_CONVERGED");
  EXPECT_STREQ(
    TerminalNmpcSolver::status_string(TerminalSolveStatus::kSolverFailure),
    "SOLVER_FAILURE");
  EXPECT_STREQ(
    TerminalNmpcSolver::status_string(TerminalSolveStatus::kTimeout),
    "TIMEOUT");
  EXPECT_STREQ(
    TerminalNmpcSolver::status_string(TerminalSolveStatus::kRejectedCandidate),
    "REJECTED_CANDIDATE");
}

TEST(TerminalNmpcSolverTest, CandidateRejectsCorruptedRealSolutionAndNeverReturnsFakeCommand)
{
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto request = request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  TerminalNmpcSolver solver;
  const auto real = solver.solve(request);
  ASSERT_TRUE(real.candidate) << real.failure_reason;
  auto evaluate = [&](const TerminalNmpcCandidate & candidate, int raw = 0,
      double kkt = 0.0, double elapsed = 0.1) {
      return TerminalNmpcSolver::validate_candidate_evidence(request, candidate, raw, kkt, elapsed);
    };
  const auto validated = evaluate(*real.candidate, *real.raw_backend_status, real.kkt_residual_max);
  EXPECT_TRUE(validated.candidate);
  EXPECT_FALSE(validated.solver_called);  // Pure validator evidence is not a new real solve.
  auto reject = [&](const TerminalNmpcCandidate & candidate) {
      const auto result = evaluate(candidate);
      EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kRejectedCandidate);
      EXPECT_FALSE(result.candidate);
      EXPECT_FALSE(result.failure_reason.empty());
      return result;
    };
  auto bad = *real.candidate;
  bad.z[0].state.position_com_ned_m.x() += 1e-5;
  EXPECT_NE(reject(bad).failure_reason.find("initial x0"), std::string::npos);
  bad = *real.candidate;
  bad.z[0].previous_control.collective_thrust_n += 1e-5;
  EXPECT_NE(reject(bad).failure_reason.find("initial x0"), std::string::npos);
  bad = *real.candidate;
  bad.z[5].state.position_com_ned_m.x() += 1e-4;
  EXPECT_GT(reject(bad).max_dynamics_defect, 1e-8);
  bad = *real.candidate;
  bad.z[5].previous_control.collective_thrust_n += 1e-4;
  EXPECT_GT(reject(bad).max_dynamics_defect, 1e-8);
  bad = *real.candidate;
  bad.u[4].collective_thrust_n = std::numeric_limits<double>::infinity();
  reject(bad);
  bad = *real.candidate;
  bad.total_cost = std::numeric_limits<double>::quiet_NaN();
  reject(bad);
  bad = *real.candidate;
  bad.z[5].state.orientation_body_frd_to_ned.coeffs() *= 1.01;
  reject(bad);
  bad = *real.candidate;
  bad.z[5].state.orientation_body_frd_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(2.5, Eigen::Vector3d::UnitZ()));
  reject(bad);  // Unit quaternion, but outside frozen SO(3) domain.

  // Dynamics-consistent but constraint-invalid path, not merely a broken enum fixture.
  bad = *real.candidate;
  for (std::size_t k = 0; k < bad.u.size(); ++k) {
    bad.u[k].collective_thrust_n = 0.0;
    bad.u[k].body_rate_sp_frd_radps.setZero();
    std::string reason;
    ASSERT_TRUE(TerminalNominalModel::rk4_step(bad.z[k].state, bad.u[k], request.parameters,
      .05, &bad.z[k+1].state, &reason)) << reason;
    bad.z[k+1].previous_control = bad.u[k];
  }
  const auto constraint_failure = reject(bad);
  EXPECT_LE(constraint_failure.max_dynamics_defect, 1e-8);
  EXPECT_LT(constraint_failure.minimum_path_margin, -1e-8);
  EXPECT_LT(constraint_failure.minimum_raw_gap_m, 0.0);
  EXPECT_GT(constraint_failure.negative_raw_gap_count, 0);

  for (double kkt : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), 1e-6, -1.0}) {
    const auto result = evaluate(*real.candidate, 0, kkt);
    EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kRejectedCandidate);
    EXPECT_FALSE(result.candidate);
  }
  for (int raw : std::array<int, 4>{ACADOS_MAXITER, ACADOS_MINSTEP, ACADOS_QP_FAILURE, -17}) {
    const auto result = evaluate(*real.candidate, raw);
    EXPECT_EQ(result.raw_backend_status, raw);
    EXPECT_FALSE(result.candidate);
    EXPECT_FALSE(result.solver_called);
    EXPECT_EQ(result.semantic_status, TerminalNmpcSolver::classify_backend_failure(raw));
  }
  for (double elapsed : {1.001, -0.1, std::numeric_limits<double>::quiet_NaN()}) {
    const auto result = evaluate(*real.candidate, 0, 0.0, elapsed);
    EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kTimeout);
    EXPECT_FALSE(result.candidate);
  }
}

TEST(TerminalNmpcSolverTest, ValidatedWarmShiftAndDiscontinuitiesResetActualBackendState)
{
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto first_request = request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  using Change = std::function<void(TerminalSolveRequest &)>;
  const std::vector<Change> changes{
    [](auto & r) {r.variant = TerminalNmpcVariant::kCenterRelative;},
    [](auto & r) {r.parameters.mass_kg = std::nextafter(r.parameters.mass_kg, 10.0);},
    [](auto & r) {++r.expected_epoch; ++r.trajectory.epoch;},
    [](auto & r) {r.request_sequence += 2;},
    [](auto & r) {
      r.request_time_s += .05; r.trajectory.source_time_s += .05;
      r.trajectory.evaluation_time_s += .05;
      for (auto & t : r.trajectory.node_times_s) {t += .05;}
    },
    [](auto & r) {
      r.trajectory.epoch_origin_s += 1.0;
      for (auto & t : r.trajectory.node_times_s) {t -= 1.0;}
    },
    [](auto & r) {r.trajectory.provenance += "_different_source";},
    [](auto & r) {r.previous_control.collective_thrust_n += .01;}
  };
  for (std::size_t index = 0; index <= changes.size(); ++index) {
    SCOPED_TRACE(index);
    TerminalNmpcSolver solver;
    const auto first = solver.solve(first_request);
    ASSERT_TRUE(first.candidate) << first.failure_reason;
    TerminalNominalState state;
    ASSERT_TRUE(TerminalNominalModel::rk4_step(config.initial_state, first.candidate->u.front(),
      config.model, .05, &state));
    auto next = request_from_config(config, state, first.candidate->u.front(), 1);
    if (index < changes.size()) {changes[index](next);}
    const auto result = solver.solve(next);
    ASSERT_TRUE(result.solver_called) << result.failure_reason;
    ASSERT_FALSE(result.attempts.empty());
    const auto & initial = result.attempts.front().initial;
    if (index == changes.size()) {
      EXPECT_EQ(result.attempts.front().initialization, "EXISTING_WARM");
      for (std::size_t k = 0; k < 20; ++k) {
        const auto expected = TerminalNominalModel::pack_control(first.candidate->u[std::min(k+1, std::size_t{19})]);
        for (int j = 0; j < 4; ++j) {EXPECT_DOUBLE_EQ(initial.u[k][j], expected(j));}
      }
    } else {
      EXPECT_EQ(result.attempts.front().initialization, "RESET_COLD");
      const auto expected = TerminalNominalModel::pack_control(next.previous_control);
      for (std::size_t k = 0; k < 20; ++k) {
        for (int j = 0; j < 4; ++j) {EXPECT_DOUBLE_EQ(initial.u[k][j], expected(j));}
        for (double value : initial.pi[k]) {EXPECT_DOUBLE_EQ(value, 0.0);}
      }
      for (const auto & stage : initial.lam) {
        for (double value : stage) {EXPECT_DOUBLE_EQ(value, 0.0);}
      }
    }
    double backend_sum = 0.0;
    for (const auto & attempt : result.attempts) {backend_sum += attempt.elapsed_s;}
    EXPECT_DOUBLE_EQ(backend_sum, result.backend_elapsed_s);
    EXPECT_GE(result.elapsed_s, result.backend_elapsed_s);
  }
}

TEST(TerminalNmpcSolverTest, InvalidRequestClearsPreviouslyValidatedHistory)
{
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto request = request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  TerminalNmpcSolver solver;
  const auto first = solver.solve(request);
  ASSERT_TRUE(first.candidate);
  auto bad = request;
  bad.variant = static_cast<TerminalNmpcVariant>(99);
  const auto invalid = solver.solve(bad);
  EXPECT_FALSE(invalid.solver_called);
  EXPECT_FALSE(invalid.candidate);
  TerminalNominalState state;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(config.initial_state, first.candidate->u.front(), config.model, .05, &state));
  const auto next = request_from_config(config, state, first.candidate->u.front(), 1);
  const auto after = solver.solve(next);
  ASSERT_FALSE(after.attempts.empty());
  EXPECT_EQ(after.attempts.front().initialization, "RESET_COLD");
  EXPECT_NE(after.warm_start_reason.find("no previous validated"), std::string::npos);
}

TEST(TerminalNmpcSnapshotTest, LosslessNumericMetadataRoundTripAndMalformedInputRejection)
{
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kRollPitch);
  terminal_nmpc_replay::Snapshot snapshot;
  snapshot.request = request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  snapshot.request.x0.position_com_ned_m.x() = -0.0;
  snapshot.request.parameters.inertia_com_body_kgm2(2, 0) = std::nextafter(0.0, 1.0);
  snapshot.request.request_sequence = std::numeric_limits<std::uint64_t>::max();
  snapshot.request.trajectory.provenance = "full metadata\nwith escaped characters\\\"";
  snapshot.initialization.pi[0] = {1e-200, -1e200};
  snapshot.initialization.lam[20] = {std::numeric_limits<double>::quiet_NaN()};
  const auto bytes = terminal_nmpc_replay::encode(snapshot);
  const auto restored = terminal_nmpc_replay::decode(bytes);
  EXPECT_EQ(bytes, terminal_nmpc_replay::encode(restored));
  EXPECT_TRUE(std::signbit(restored.request.x0.position_com_ned_m.x()));
  auto bad = bytes; bad.pop_back();
  EXPECT_THROW(terminal_nmpc_replay::decode(bad), std::runtime_error);
  bad = bytes; bad.push_back(0);
  EXPECT_THROW(terminal_nmpc_replay::decode(bad), std::runtime_error);
  bad = bytes; bad[0] = 255;
  EXPECT_THROW(terminal_nmpc_replay::decode(bad), std::runtime_error);
}

#ifdef TERMINAL_REPLAY_SNAPSHOT_PATH
// LEGACY ONLY: these original bitwise/MAXITER assertions are deliberately unchanged.
// Execute the read-only NH0=0 artifact for this evidence, not the repaired backend.
TEST(TerminalNmpcLegacyReplayTest, ResetColdFreshColdAndFailureHistoryAreDeterministic)
{
  const auto snapshot = terminal_nmpc_replay::read_snapshot(TERMINAL_REPLAY_SNAPSHOT_PATH);
  TerminalNmpcSolver solver;
  for (const auto & request : snapshot.prefix_requests) {
    const auto prefix = solver.solve(request);
    ASSERT_TRUE(prefix.candidate) << prefix.failure_reason;
  }
  const auto warm = solver.diagnose_once(snapshot.request, TerminalDiagnosticInitialization::kExistingWarm);
  ASSERT_EQ(warm.attempts.size(), 1U);
  EXPECT_EQ(terminal_nmpc_replay::encode_initialization(warm.attempts[0].initial),
    terminal_nmpc_replay::encode_initialization(snapshot.initialization));
  EXPECT_FALSE(warm.candidate);
  EXPECT_EQ(warm.raw_backend_status, ACADOS_MAXITER);
  const auto & failed_attempt = warm.attempts.front();
  EXPECT_FALSE(failed_attempt.eval_residual_at_max_iter);
  EXPECT_EQ(failed_attempt.cached_residual_iterate_index, 99);
  EXPECT_EQ(failed_attempt.final_output_iterate_index, 100);
  EXPECT_TRUE(failed_attempt.final_iterate_finite);
  EXPECT_FALSE(failed_attempt.final_iterate.pi[19].empty());
  EXPECT_FALSE(failed_attempt.final_iterate.lam[20].empty());
  ASSERT_EQ(failed_attempt.statistics.size(), 101U);
  for (int column = 1; column <= 4; ++column) {
    EXPECT_DOUBLE_EQ(failed_attempt.statistics[99][column], failed_attempt.statistics[100][column]);
  }
  const auto preserved_failed_output = terminal_nmpc_replay::encode_initialization(failed_attempt.final_iterate);
  solver.reset();
  const auto reset = solver.diagnose_once(snapshot.request, TerminalDiagnosticInitialization::kResetCold);
  TerminalNmpcSolver fresh;
  const auto cold = fresh.diagnose_once(snapshot.request, TerminalDiagnosticInitialization::kResetCold);
  ASSERT_EQ(reset.attempts.size(), 1U);
  ASSERT_EQ(cold.attempts.size(), 1U);
  EXPECT_EQ(terminal_nmpc_replay::encode_initialization(reset.attempts[0].initial),
    terminal_nmpc_replay::encode_initialization(cold.attempts[0].initial));
  EXPECT_EQ(reset.attempts[0].statistics, cold.attempts[0].statistics);
  EXPECT_EQ(reset.attempts[0].residuals, cold.attempts[0].residuals);
  EXPECT_EQ(terminal_nmpc_replay::encode_initialization(reset.attempts[0].final_iterate),
    terminal_nmpc_replay::encode_initialization(cold.attempts[0].final_iterate));
  EXPECT_EQ(preserved_failed_output, terminal_nmpc_replay::encode_initialization(failed_attempt.final_iterate));
  EXPECT_FALSE(reset.candidate);
  EXPECT_FALSE(cold.candidate);
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kRollPitch);
  const auto next = request_from_config(config, snapshot.request.x0, snapshot.request.previous_control, 3);
  const auto after = fresh.solve(next);
  ASSERT_TRUE(after.solver_called) << after.failure_reason;
  ASSERT_FALSE(after.attempts.empty());
  EXPECT_EQ(after.attempts.front().initialization, "RESET_COLD");
  EXPECT_NE(after.warm_start_reason.find("no previous validated"), std::string::npos);
}

TEST(TerminalNmpcReplayTest, RepairedSameInputColdDeterminismAndActualFailureHistory)
{
  const auto snapshot = terminal_nmpc_replay::read_snapshot(TERMINAL_REPLAY_SNAPSHOT_PATH);
  const auto identity = terminal_nmpc_replay::encode(snapshot);
  TerminalNmpcSolver solver;
  for (const auto & request : snapshot.prefix_requests) {
    const auto prefix = solver.solve(request);
    ASSERT_TRUE(prefix.candidate) << prefix.failure_reason;
  }
  const auto current = solver.solve(snapshot.request);
  ASSERT_FALSE(current.attempts.empty());
  EXPECT_EQ(current.attempts.front().initial.lam[0].size(), 106U);
  const auto x0 = TerminalNominalModel::pack_state(snapshot.request.x0);
  const auto a0 = TerminalNominalModel::pack_control(snapshot.request.previous_control);
  for (int j = 0; j < 10; ++j) {EXPECT_DOUBLE_EQ(current.attempts.front().initial.z[0][j], x0(j));}
  for (int j = 0; j < 4; ++j) {EXPECT_DOUBLE_EQ(current.attempts.front().initial.z[0][10+j], a0(j));}
  // 不要求历史缺陷继续导致MAXITER；若实际失败则严格验证失败清history。
  if (current.semantic_status != TerminalSolveStatus::kValidatedCandidate) {
    EXPECT_FALSE(current.candidate);
    auto next = snapshot.request;
    ++next.request_sequence;
    next.request_time_s += .05;
    next.trajectory.source_time_s += .05;
    next.trajectory.evaluation_time_s += .05;
    for (auto & time : next.trajectory.node_times_s) {time += .05;}
    const auto after = solver.solve(next);
    ASSERT_FALSE(after.attempts.empty());
    EXPECT_EQ(after.attempts.front().initialization, "RESET_COLD");
    EXPECT_NE(after.warm_start_reason.find("no previous validated"), std::string::npos);
  } else {
    ASSERT_TRUE(current.candidate);
    EXPECT_EQ(current.raw_backend_status, 0);
    EXPECT_LE(current.kkt_residual_max, 1e-7);
  }
  solver.reset();
  const auto reset = solver.diagnose_once(snapshot.request, TerminalDiagnosticInitialization::kResetCold);
  TerminalNmpcSolver fresh;
  const auto cold = fresh.diagnose_once(snapshot.request, TerminalDiagnosticInitialization::kResetCold);
  ASSERT_EQ(reset.attempts.size(), 1U);
  ASSERT_EQ(cold.attempts.size(), 1U);
  EXPECT_EQ(terminal_nmpc_replay::encode_initialization(reset.attempts[0].initial),
    terminal_nmpc_replay::encode_initialization(cold.attempts[0].initial));
  EXPECT_EQ(reset.attempts[0].statistics, cold.attempts[0].statistics);
  EXPECT_EQ(reset.attempts[0].residuals, cold.attempts[0].residuals);
  EXPECT_EQ(reset.raw_backend_status, cold.raw_backend_status);
  EXPECT_EQ(terminal_nmpc_replay::encode_initialization(reset.attempts[0].final_iterate),
    terminal_nmpc_replay::encode_initialization(cold.attempts[0].final_iterate));
  for (const auto * result : {&reset, &cold}) {
    if (result->raw_backend_status != 0) {EXPECT_FALSE(result->candidate);}
  }
  EXPECT_EQ(identity, terminal_nmpc_replay::encode(snapshot));
  EXPECT_EQ(snapshot.initialization.lam[0].size(), 28U);  // old bytes remain old, never padded.
}

TEST(TerminalNmpcSolverTest, CertificateFailureClearsValidatedHistoryWithoutNumericalBugDependency)
{
  const auto config = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  const auto request = request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  TerminalNmpcSolver solver;
  const auto first = solver.solve(request);
  ASSERT_TRUE(first.candidate);
  const auto infeasible = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kInfeasible);
  const auto rejected = solver.solve(request_from_config(
    infeasible, infeasible.initial_state, infeasible.initial_previous_control, 0));
  EXPECT_EQ(rejected.semantic_status, TerminalSolveStatus::kInfeasibleWithCertificate);
  EXPECT_FALSE(rejected.solver_called);
  EXPECT_FALSE(rejected.candidate);
  EXPECT_TRUE(rejected.attempts.empty());
  TerminalNominalState state;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(config.initial_state, first.candidate->u.front(), config.model, .05, &state));
  const auto after = solver.solve(request_from_config(config, state, first.candidate->u.front(), 1));
  ASSERT_FALSE(after.attempts.empty());
  EXPECT_EQ(after.attempts.front().initialization, "RESET_COLD");
  EXPECT_NE(after.warm_start_reason.find("no previous validated"), std::string::npos);
}

TEST(TerminalNmpcInitialBindingTest, RuntimeLayoutFunctionsAndBoundsAreActuallyBound)
{
  auto destroy = [](terminal_landing_solver_capsule * c) {
      if (c) {terminal_landing_acados_free(c); terminal_landing_acados_free_capsule(c);}
    };
  auto * raw = terminal_landing_acados_create_capsule();
  ASSERT_NE(raw, nullptr);
  ASSERT_EQ(terminal_landing_acados_create(raw), 0);
  std::unique_ptr<terminal_landing_solver_capsule, decltype(destroy)> capsule(raw, destroy);
  auto * cfg = terminal_landing_acados_get_nlp_config(raw);
  auto * dims = terminal_landing_acados_get_nlp_dims(raw);
  auto * input = terminal_landing_acados_get_nlp_in(raw);
  auto * output = terminal_landing_acados_get_nlp_out(raw);
  for (int k = 0; k <= 20; ++k) {
    SCOPED_TRACE(k);
    const auto * cd = static_cast<const ocp_nlp_constraints_bgh_dims *>(dims->constraints[k]);
    const auto * cm = static_cast<const ocp_nlp_constraints_bgh_model *>(input->constraints[k]);
    EXPECT_EQ(cd->nh, k < 20 ? 39 : 42);
    EXPECT_EQ(cd->nbx, k == 0 ? 14 : 0);
    EXPECT_EQ(cd->nbu, 0); EXPECT_EQ(cd->ng, 0); EXPECT_EQ(cd->ns, 0);
    EXPECT_EQ(dims->nx[k], 14); EXPECT_EQ(dims->nu[k], k < 20 ? 4 : 0);
    EXPECT_EQ(dims->nz[k], 0); EXPECT_EQ(dims->ns[k], 0);
    EXPECT_EQ(ocp_nlp_dims_get_from_attr(cfg, dims, output, k, "lam"), k == 0 ? 106 : k < 20 ? 78 : 84);
    ASSERT_NE(cm->nl_constr_h_fun, nullptr);
    ASSERT_NE(cm->nl_constr_h_fun_jac, nullptr);
    if (k == 0) {
      EXPECT_EQ(static_cast<const void *>(cm->nl_constr_h_fun), static_cast<const void *>(&raw->nl_constr_h_0_fun));
      EXPECT_EQ(static_cast<const void *>(cm->nl_constr_h_fun_jac), static_cast<const void *>(&raw->nl_constr_h_0_fun_jac));
      for (int j = 0; j < 14; ++j) {EXPECT_EQ(cm->idxb[j], j + 4);}
    }
    std::vector<double> lower(cd->nh), upper(cd->nh);
    ocp_nlp_constraints_bgh_model_get(cfg->constraints[k], dims->constraints[k], input->constraints[k], "lh", lower.data());
    ocp_nlp_constraints_bgh_model_get(cfg->constraints[k], dims->constraints[k], input->constraints[k], "uh", upper.data());
    for (int j = 0; j < cd->nh; ++j) {EXPECT_DOUBLE_EQ(lower[j], 0.0); EXPECT_DOUBLE_EQ(upper[j], 1e12);}
  }
}

TEST(TerminalNmpcInitialBindingTest, BoundGeneratedFunctionsMatchCppReferenceAndFirstControlSlew)
{
  const auto snapshot = terminal_nmpc_replay::read_snapshot(TERMINAL_REPLAY_SNAPSHOT_PATH);
  const auto & request = snapshot.request;
  auto destroy = [](terminal_landing_solver_capsule * c) {
      if (c) {terminal_landing_acados_free(c); terminal_landing_acados_free_capsule(c);}
    };
  auto * raw = terminal_landing_acados_create_capsule();
  ASSERT_NE(raw, nullptr); ASSERT_EQ(terminal_landing_acados_create(raw), 0);
  std::unique_ptr<terminal_landing_solver_capsule, decltype(destroy)> capsule(raw, destroy);
  auto * input = terminal_landing_acados_get_nlp_in(raw);
  auto * model = static_cast<ocp_nlp_constraints_bgh_model *>(input->constraints[0]);
  ASSERT_NE(model->nl_constr_h_fun, nullptr); ASSERT_NE(model->nl_constr_h_fun_jac, nullptr);
  Eigen::Matrix<double, 14, 1> z;
  z.head<10>() = TerminalNominalModel::pack_state(request.x0);
  z.tail<4>() = TerminalNominalModel::pack_control(request.previous_control);
  std::array<double, 54> p{};
  const auto deck = TerminalNominalModel::pack_deck_node(request.trajectory.nodes[0]);
  const auto physical = TerminalNominalModel::pack_parameters(request.parameters);
  for (int j = 0; j < 19; ++j) {p[j] = deck(j);}
  for (int j = 0; j < 33; ++j) {p[19+j] = physical(j);}
  for (const auto flags : {std::array<double, 2>{0., 0.}, {1., 0.}, {0., 1.}}) {
    p[52] = flags[0]; p[53] = flags[1];
    ASSERT_EQ(terminal_landing_acados_update_params(raw, 0, p.data(), 54), 0);
    for (int fixture = 0; fixture < 3; ++fixture) {
      SCOPED_TRACE(fixture);
      auto control = request.previous_control;
      if (fixture == 1) {control.collective_thrust_n += 3.3;}
      if (fixture == 2) {control.collective_thrust_n = 31.0;}
      Eigen::Vector4d u = TerminalNominalModel::pack_control(control);
      Eigen::Matrix<double, 39, 1> reference, value, jac_value;
      Eigen::Matrix<double, 18, 39> jac;
      std::string reason;
      ASSERT_TRUE(TerminalNominalModel::path_margins(request.x0, request.previous_control, control,
        request.trajectory.nodes[0], request.parameters, &reference, &reason)) << reason;
      double empty = 0.0;
      ext_fun_arg_t input_type[] = {COLMAJ, COLMAJ, COLMAJ};
      ext_fun_arg_t output_type[] = {COLMAJ, COLMAJ, COLMAJ};
      void * args[] = {z.data(), u.data(), &empty};
      void * value_output[] = {value.data()};
      void * jac_output[] = {jac_value.data(), jac.data(), &empty};
      // 经backend实际存储的callback求值，而非另找一个未绑定的导出符号。
      model->nl_constr_h_fun->evaluate(model->nl_constr_h_fun, input_type, args, output_type, value_output);
      model->nl_constr_h_fun_jac->evaluate(model->nl_constr_h_fun_jac, input_type, args, output_type, jac_output);
      EXPECT_LE((value - reference).cwiseAbs().maxCoeff(), 1e-9);
      EXPECT_LE((jac_value - reference).cwiseAbs().maxCoeff(), 1e-9);
      EXPECT_NEAR(jac(0, 20), 1.0/30.0, 1e-9);  // amplitude is u0, not memory a0.
      EXPECT_DOUBLE_EQ(jac(14, 20), 0.0);
      EXPECT_NEAR(jac(0, 28), -1.0/3.0, 1e-9);
      EXPECT_NEAR(jac(14, 28), 1.0/3.0, 1e-9);  // slew is u0-a0.
      if (fixture == 0) {EXPECT_GE(value.minCoeff(), 0.0); EXPECT_DOUBLE_EQ(value(28), 1.0);}
      if (fixture == 1) {EXPECT_GE(value.segment<8>(20).minCoeff(), 0.0); EXPECT_NEAR(value(28), -0.1, 1e-9);}
      if (fixture == 2) {EXPECT_LT(value(21), 0.0);}
    }
  }
}

TEST(TerminalNmpcReplayGate, FixedCycleTwoRequiresActualValidatedCandidate)
{
  const auto snapshot = terminal_nmpc_replay::read_snapshot(TERMINAL_REPLAY_SNAPSHOT_PATH);
  TerminalNmpcSolver solver;
  for (const auto & request : snapshot.prefix_requests) {
    const auto prefix = solver.solve(request);
    ASSERT_TRUE(prefix.candidate) << prefix.failure_reason;
  }
  const auto result = solver.solve(snapshot.request);
  double backend_sum = 0.0;
  for (const auto & attempt : result.attempts) {
    backend_sum += attempt.elapsed_s;
    EXPECT_FALSE(attempt.statistics.empty());
    EXPECT_EQ(attempt.statistics.size(), static_cast<std::size_t>(attempt.sqp_iterations + 1));
    EXPECT_TRUE(attempt.final_iterate_finite);
  }
  EXPECT_DOUBLE_EQ(result.backend_elapsed_s, backend_sum);
  EXPECT_GE(result.elapsed_s, backend_sum);
  if (result.warm_attempt_raw_backend_status) {
    ASSERT_EQ(result.attempts.size(), 2U);
    EXPECT_EQ(*result.warm_attempt_raw_backend_status, result.attempts[0].raw_status);
    EXPECT_EQ(result.raw_backend_status, result.attempts[1].raw_status);
  }
  // Intentional promotion gate: MUST stay red while the actual convergence blocker exists.
  EXPECT_EQ(result.semantic_status, TerminalSolveStatus::kValidatedCandidate) << result.failure_reason;
  EXPECT_TRUE(result.candidate.has_value());
  EXPECT_EQ(result.raw_backend_status, 0);
  EXPECT_LE(result.kkt_residual_max, 1e-7);
  EXPECT_LE(result.elapsed_s, 1.0);
  if (result.candidate) {
    EXPECT_LE(result.max_dynamics_defect, 1e-8);
    EXPECT_GE(result.minimum_path_margin, -1e-8);
    EXPECT_GE(result.minimum_terminal_margin, -1e-8);
    EXPECT_LE(result.quaternion_norm_error, 1e-8);
    EXPECT_EQ(result.negative_raw_gap_count, 0);
  }
}
#endif

}  // namespace
}  // namespace aruco_precision_landing_cpp

// Append this fragment after terminal_nmpc_solver_test.cpp's closing namespaces.
// It deliberately calls regularization callbacks only: no NLP/QP solve is invoked.
// Each execution needs a fresh cwd, because fixture evidence uses O_EXCL.
#if defined(TERMINAL_CURVATURE_GUARD) && TERMINAL_CURVATURE_GUARD

#include <gtest/gtest.h>
#include <acados/ocp_nlp/ocp_nlp_sqp.h>
#include <acados/ocp_nlp/ocp_nlp_reg_project.h>
#include <blasfeo_d_aux.h>
#include <fcntl.h>
#include <unistd.h>
#include "acados_solver_terminal_landing.h"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "aruco_precision_landing_cpp/terminal_nmpc_solver.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
namespace curvature_guard_fixture
{
using Bytes = std::vector<unsigned char>;
using Matrices = std::vector<std::vector<double>>;
constexpr int kN = 20;
constexpr int kNx = 14;
constexpr int kNu = 4;

void append_bytes(Bytes * bytes, const void * source, std::size_t size)
{
  if (size != 0U) {
    const auto * first = static_cast<const unsigned char *>(source);
    bytes->insert(bytes->end(), first, first + size);
  }
}

void append_matrix_bytes(Bytes * bytes, const blasfeo_dmat & matrix)
{
  append_bytes(bytes, &matrix, sizeof(matrix));
  append_bytes(bytes, matrix.mem, static_cast<std::size_t>(matrix.memsize));
}

void append_vector_bytes(Bytes * bytes, const blasfeo_dvec & vector)
{
  append_bytes(bytes, &vector, sizeof(vector));
  append_bytes(bytes, vector.mem, static_cast<std::size_t>(vector.memsize));
}

/** @brief 创建真实PROJECT capsule并显式填充固定x0的QP；只调用regularizer，不调用solve。 */
class Fixture
{
public:
  Fixture()
  : capsule_(create(), &destroy)
  {
    config = terminal_landing_acados_get_nlp_config(capsule_.get());
    dims = terminal_landing_acados_get_nlp_dims(capsule_.get());
    solver = terminal_landing_acados_get_nlp_solver(capsule_.get());
    options = static_cast<ocp_nlp_sqp_opts *>(
      terminal_landing_acados_get_nlp_opts(capsule_.get()))->nlp_opts;
    memory = static_cast<ocp_nlp_sqp_memory *>(solver->mem)->nlp_mem;
    qp = memory->qp_in;
    if (terminal_landing_acados_get_nlp_plan(capsule_.get())->regularization != PROJECT ||
      static_cast<ocp_nlp_reg_project_opts *>(options->regularize)->epsilon != 1.0e-4 ||
      dims->N != kN || qp->dim->nb[0] != kNx || qp->dim->nbx[0] != kNx ||
      qp->dim->nbxe[0] != kNx || qp->dim->nbu[0] != 0 || qp->dim->nbue[0] != 0 ||
      qp->dim->nge[0] != 0)
    {
      throw std::runtime_error("curvature fixture requires pinned PROJECT epsilon and fixed x0 layout");
    }
    for (int k = 0; k <= kN; ++k) {
      if (dims->nx[k] != kNx || dims->nu[k] != (k < kN ? kNu : 0) ||
        dims->ns[k] != 0 || dims->nz[k] != 0 ||
        (k > 0 && (qp->dim->nb[k] != 0 || qp->dim->nbxe[k] != 0 ||
        qp->dim->nbue[k] != 0 || qp->dim->nge[k] != 0)))
      {
        throw std::runtime_error("curvature fixture layout differs from frozen 20/14/4 OCP");
      }
    }
    // Precompute aliases memory but does not initialize constraint indices as solve does.
    for (int j = 0; j < kNx; ++j) {qp->idxb[0][j] = kNu + j; qp->idxe[0][j] = j;}
    set_hessians(1.0, 1.0);
    for (int k = 0; k < kN; ++k) {
      std::vector<double> a(kNx * kNx), b(kNx * kNu);
      for (int column = 0; column < kNx; ++column) {
        for (int row = 0; row < kNx; ++row) {
          a[static_cast<std::size_t>(row + column * kNx)] =
            (row == column ? 0.16 : 0.0) +
            0.0001 * (1 + row + 2 * column + k);
        }
      }
      for (int column = 0; column < kNu; ++column) {
        for (int row = 0; row < kNx; ++row) {
          b[static_cast<std::size_t>(row + column * kNx)] =
            0.0007 * (1 + 2 * row + column + 3 * k);
        }
      }
      set_dynamics(k, a, b);
    }
  }

  void set_hessians(double control_diagonal, double state_diagonal)
  {
    for (int k = 0; k <= kN; ++k) {
      const int nu = k < kN ? kNu : 0;
      const int nv = nu + kNx;
      std::vector<double> packed(static_cast<std::size_t>((nv + 1) * nv), 0.0);
      for (int column = 0; column < nv; ++column) {
        packed[static_cast<std::size_t>(column + column * (nv + 1))] =
          column < nu ? control_diagonal : state_diagonal;
        // Upper-triangle and gradient-row sentinels must survive a no-op bitwise.
        for (int row = 0; row < column; ++row) {
          packed[static_cast<std::size_t>(row + column * (nv + 1))] =
            0.71 + 0.001 * (k + 2 * row + 3 * column);
        }
        packed[static_cast<std::size_t>(nv + column * (nv + 1))] =
          -0.23 - 0.003 * (k + column);
      }
      std::memset(qp->RSQrq[k].mem, 0, static_cast<std::size_t>(qp->RSQrq[k].memsize));
      blasfeo_pack_dmat(nv + 1, nv, packed.data(), nv + 1, &qp->RSQrq[k], 0, 0);
    }
  }

  void set_dynamics(int k, const std::vector<double> & a, const std::vector<double> & b)
  {
    std::vector<double> packed((kNu + kNx + 1) * kNx);
    for (int next = 0; next < kNx; ++next) {
      for (int input = 0; input < kNu; ++input) {
        packed[static_cast<std::size_t>(input + next * 19)] =
          b[static_cast<std::size_t>(next + input * kNx)];
      }
      for (int state = 0; state < kNx; ++state) {
        packed[static_cast<std::size_t>(kNu + state + next * 19)] =
          a[static_cast<std::size_t>(next + state * kNx)];
      }
      packed[static_cast<std::size_t>(18 + next * 19)] = -0.001 * (1 + k + next);
    }
    blasfeo_pack_dmat(19, kNx, packed.data(), 19, &qp->BAbt[k], 0, 0);
  }

  void set_scaled_identity_dynamics(double diagonal)
  {
    for (int k = 0; k < kN; ++k) {
      auto b = dynamics(false)[static_cast<std::size_t>(k)];
      std::vector<double> a(kNx * kNx, 0.0);
      for (int j = 0; j < kNx; ++j) {a[static_cast<std::size_t>(j + j * kNx)] = diagonal;}
      set_dynamics(k, a, b);
    }
  }

  Matrices hessians() const
  {
    Matrices result;
    for (int k = 0; k <= kN; ++k) {
      const int nv = kNx + (k < kN ? kNu : 0);
      std::vector<double> h(static_cast<std::size_t>(nv * nv));
      blasfeo_unpack_dmat(nv, nv, &qp->RSQrq[k], 0, 0, h.data(), nv);
      for (int column = 0; column < nv; ++column) {
        for (int row = 0; row < column; ++row) {
          h[static_cast<std::size_t>(row + column * nv)] =
            h[static_cast<std::size_t>(column + row * nv)];
        }
      }
      result.push_back(std::move(h));
    }
    return result;
  }

  Matrices dynamics(bool state_matrix) const
  {
    Matrices result;
    const int columns = state_matrix ? kNx : kNu;
    for (int k = 0; k < kN; ++k) {
      std::vector<double> packed(19 * kNx), matrix(kNx * columns);
      blasfeo_unpack_dmat(19, kNx, &qp->BAbt[k], 0, 0, packed.data(), 19);
      for (int column = 0; column < columns; ++column) {
        for (int row = 0; row < kNx; ++row) {
          matrix[static_cast<std::size_t>(row + column * kNx)] =
            packed[static_cast<std::size_t>((state_matrix ? kNu : 0) + column + row * 19)];
        }
      }
      result.push_back(std::move(matrix));
    }
    return result;
  }

  Bytes raw_hessian_storage() const
  {
    Bytes result;
    for (int k = 0; k <= kN; ++k) {append_matrix_bytes(&result, qp->RSQrq[k]);}
    return result;
  }

  Bytes non_hessian_storage() const
  {
    Bytes result;
    for (int k = 0; k <= kN; ++k) {
      append_matrix_bytes(&result, qp->DCt[k]);
      for (auto * vector : {&qp->rqz[k], &qp->d[k], &qp->d_mask[k], &qp->m[k], &qp->Z[k]}) {
        append_vector_bytes(&result, *vector);
      }
      append_bytes(&result, qp->idxb[k], static_cast<std::size_t>(qp->dim->nb[k]) * sizeof(int));
      append_bytes(&result, qp->idxs_rev[k],
        static_cast<std::size_t>(qp->dim->nb[k] + qp->dim->ng[k]) * sizeof(int));
      const int ne = qp->dim->nbue[k] + qp->dim->nbxe[k] + qp->dim->nge[k];
      append_bytes(&result, qp->idxe[k], static_cast<std::size_t>(ne) * sizeof(int));
      append_bytes(&result, &qp->diag_H_flag[k], sizeof(int));
      const int nv = kNx + (k < kN ? kNu : 0);
      std::vector<double> gradient_row(static_cast<std::size_t>(nv));
      blasfeo_unpack_dmat(1, nv, &qp->RSQrq[k], nv, 0, gradient_row.data(), 1);
      append_bytes(&result, gradient_row.data(), gradient_row.size() * sizeof(double));
      for (auto * vector : {&memory->qp_out->ux[k], &memory->qp_out->lam[k], &memory->qp_out->t[k]}) {
        append_vector_bytes(&result, *vector);
      }
      if (k < kN) {
        append_matrix_bytes(&result, qp->BAbt[k]);
        append_vector_bytes(&result, qp->b[k]);
        append_vector_bytes(&result, memory->qp_out->pi[k]);
      }
    }
    return result;
  }

  void callback(bool lhs)
  {
    const auto function = lhs ? config->regularize->regularize_lhs : config->regularize->regularize;
    function(config->regularize, dims->regularize, options->regularize, memory->regularize_mem);
  }

  ocp_nlp_config * config{nullptr};
  ocp_nlp_dims * dims{nullptr};
  ocp_nlp_solver * solver{nullptr};
  ocp_nlp_opts * options{nullptr};
  ocp_nlp_memory * memory{nullptr};
  ocp_qp_in * qp{nullptr};

private:
  static terminal_landing_solver_capsule * create()
  {
    auto * capsule = terminal_landing_acados_create_capsule();
    if (capsule == nullptr) {throw std::runtime_error("curvature fixture capsule allocation failed");}
    if (terminal_landing_acados_create(capsule) != 0) {
      terminal_landing_acados_free_capsule(capsule);
      throw std::runtime_error("curvature fixture capsule create failed");
    }
    return capsule;
  }
  static void destroy(terminal_landing_solver_capsule * capsule)
  {
    terminal_landing_acados_free(capsule);
    terminal_landing_acados_free_capsule(capsule);
  }
  std::unique_ptr<terminal_landing_solver_capsule, decltype(&destroy)> capsule_;
};

// Strings retain NaN/Inf inputs in strict JSON and also parse with NumPy dtype=float.
void json_number(std::ostream & stream, double value)
{
  if (std::isfinite(value)) {stream << value;}
  else if (std::isnan(value)) {stream << "\"NaN\"";}
  else {stream << (value > 0.0 ? "\"Infinity\"" : "\"-Infinity\"");}
}
void json_string(std::ostream & stream, const std::string & value)
{
  stream << '"';
  for (const unsigned char character : value) {
    if (character == '"' || character == '\\') {stream << '\\' << character;}
    else if (character < 0x20U) {
      constexpr char digits[] = "0123456789abcdef";
      stream << "\\u00" << digits[character >> 4U] << digits[character & 0x0fU];
    } else {stream << character;}
  }
  stream << '"';
}
template<typename Sequence>
void json_numbers(std::ostream & stream, const Sequence & sequence)
{
  stream << '[';
  for (std::size_t j = 0; j < sequence.size(); ++j) {
    if (j != 0U) {stream << ',';} json_number(stream, static_cast<double>(sequence[j]));
  }
  stream << ']';
}
void json_matrices(std::ostream & stream, const Matrices & matrices)
{
  stream << '[';
  for (std::size_t k = 0; k < matrices.size(); ++k) {
    if (k != 0U) {stream << ',';} json_numbers(stream, matrices[k]);
  }
  stream << ']';
}
template<typename Event>
void json_event(std::ostream & stream, const Event & event)
{
  stream << "{\"valid\":" << (event.valid ? "true" : "false")
         << ",\"projected\":" << (event.projected ? "true" : "false");
  stream << ",\"minimum_eigenvalue\":"; json_number(stream, event.minimum_eigenvalue);
  stream << ",\"reduced_inf_norm\":"; json_number(stream, event.reduced_inf_norm);
  stream << ",\"rho\":"; json_number(stream, event.rho);
  stream << ",\"post_minimum_eigenvalue\":"; json_number(stream, event.post_minimum_eigenvalue);
  stream << ",\"hessian_before\":"; json_matrices(stream, event.hessian_before);
  stream << ",\"hessian_after\":"; json_matrices(stream, event.hessian_after);
  stream << ",\"dynamics_a\":"; json_matrices(stream, event.dynamics_a);
  stream << ",\"dynamics_b\":"; json_matrices(stream, event.dynamics_b);
  stream << ",\"reduced_before\":"; json_numbers(stream, event.reduced_before);
  stream << ",\"reduced_after\":"; json_numbers(stream, event.reduced_after);
  stream << ",\"failure_reason\":"; json_string(stream, event.failure_reason); stream << '}';
}

void write_exclusive(const std::string & name, const std::string & payload)
{
  const auto directory = std::filesystem::current_path() / "guard_math_cases";
  std::filesystem::create_directories(directory);
  const auto path = directory / (name + ".json");
  const int descriptor = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
  if (descriptor < 0) {throw std::runtime_error("exclusive guard fixture evidence create failed: " + path.string());}
  std::size_t offset = 0;
  while (offset < payload.size()) {
    const auto written = ::write(descriptor, payload.data() + offset, payload.size() - offset);
    if (written < 0 && errno == EINTR) {continue;}
    if (written <= 0) {::close(descriptor); throw std::runtime_error("guard fixture evidence write failed");}
    offset += static_cast<std::size_t>(written);
  }
  if (::close(descriptor) != 0) {throw std::runtime_error("guard fixture evidence close failed");}
}

struct Observation
{
  bool raw_hessians_unchanged;
  bool non_hessian_data_unchanged;
};

Observation run_case(
  const std::string & name, Fixture & fixture, TerminalQpCurvatureGuard & guard, bool lhs = false)
{
  const auto raw_before = fixture.raw_hessian_storage();
  const auto other_before = fixture.non_hessian_storage();
  const auto hessian_before = fixture.hessians();
  const auto a = fixture.dynamics(true);
  const auto b = fixture.dynamics(false);
  const std::vector<int> idxb(fixture.qp->idxb[0], fixture.qp->idxb[0] + kNx);
  const std::vector<int> idxe(fixture.qp->idxe[0], fixture.qp->idxe[0] + kNx);
  EXPECT_NO_THROW(fixture.callback(lhs));
  const Observation observation{
    raw_before == fixture.raw_hessian_storage(),
    other_before == fixture.non_hessian_storage()};
  std::ostringstream stream;
  stream << std::setprecision(std::numeric_limits<double>::max_digits10);
  stream << "{\"schema\":\"terminal-curvature-real-qp-fixture-v1\",\"name\":" << std::quoted(name)
         << ",\"solver_calls\":0,\"callback\":" << std::quoted(lhs ? "regularize_lhs" : "regularize")
         << ",\"N\":20,\"nx\":14,\"nu\":4,\"reduced_dimension\":80,\"delta_z0_fixed\":true,"
         << "\"matrix_order\":\"column_major\",\"variable_order\":\"u4_z14_terminal_z14\","
         << "\"floating_encoding\":\"finite_numbers_or_NaN_Infinity_string_tokens\",\"epsilon\":0.0001,"
         << "\"enabled\":" << (guard.enabled() ? "true" : "false")
         << ",\"bindings_verified\":" << (guard.bindings_verified() ? "true" : "false")
         << ",\"failed\":" << (guard.failed() ? "true" : "false")
         << ",\"raw_rsq_rq_unchanged\":" << (observation.raw_hessians_unchanged ? "true" : "false")
         << ",\"non_hessian_data_unchanged\":" << (observation.non_hessian_data_unchanged ? "true" : "false")
         << ",\"initial_nb\":" << fixture.qp->dim->nb[0]
         << ",\"initial_ng\":" << fixture.qp->dim->ng[0]
         << ",\"initial_nbxe\":" << fixture.qp->dim->nbxe[0];
  stream << ",\"initial_idxb\":"; json_numbers(stream, idxb);
  stream << ",\"initial_idxe\":"; json_numbers(stream, idxe);
  stream << ",\"fixture_hessian_before\":"; json_matrices(stream, hessian_before);
  stream << ",\"fixture_hessian_after\":"; json_matrices(stream, fixture.hessians());
  stream << ",\"fixture_dynamics_a\":"; json_matrices(stream, a);
  stream << ",\"fixture_dynamics_b\":"; json_matrices(stream, b);
  stream << ",\"events\":[";
  for (std::size_t j = 0; j < guard.events().size(); ++j) {
    if (j != 0U) {stream << ',';} json_event(stream, guard.events()[j]);
  }
  stream << "]}\n";
  write_exclusive(name, stream.str());
  EXPECT_TRUE(observation.non_hessian_data_unchanged);
  return observation;
}

void expect_failed_without_writes(
  const std::string & name, Fixture & fixture, TerminalQpCurvatureGuard & guard)
{
  const auto observation = run_case(name, fixture, guard);
  EXPECT_TRUE(guard.failed());
  EXPECT_TRUE(observation.raw_hessians_unchanged);
  ASSERT_EQ(guard.events().size(), 1U);
  EXPECT_FALSE(guard.events().front().valid);
  EXPECT_FALSE(guard.events().front().projected);
  EXPECT_FALSE(guard.events().front().failure_reason.empty());
}
}  // namespace curvature_guard_fixture

TEST(TerminalQpCurvatureGuardTest, PositiveCurvaturePreservesEveryRawHessianByte)
{
  namespace fixture = curvature_guard_fixture;
  for (const bool lhs : {false, true}) {
    fixture::Fixture qp;
    TerminalQpCurvatureGuard guard(qp.config, qp.solver);
    ASSERT_TRUE(guard.enabled()); ASSERT_TRUE(guard.bindings_verified());
    guard.begin_attempt();
    const auto observation = fixture::run_case(lhs ? "positive_lhs" : "positive_regularize", qp, guard, lhs);
    EXPECT_FALSE(guard.failed()); EXPECT_TRUE(observation.raw_hessians_unchanged);
    ASSERT_EQ(guard.events().size(), 1U);
    const auto & event = guard.events().front();
    EXPECT_TRUE(event.valid); EXPECT_FALSE(event.projected);
    EXPECT_GT(event.minimum_eigenvalue, event.rho);
    EXPECT_EQ(event.hessian_before, event.hessian_after);
    EXPECT_EQ(event.hessian_before, qp.hessians());
    EXPECT_EQ(event.dynamics_a, qp.dynamics(true)); EXPECT_EQ(event.dynamics_b, qp.dynamics(false));
    EXPECT_EQ(event.reduced_before.size(), 80U * 80U);
    EXPECT_EQ(event.reduced_before, event.reduced_after);
    // Native PROJECT rhs and dual corrections are no-ops with the wrapper config, too.
    const auto raw = qp.raw_hessian_storage(); const auto other = qp.non_hessian_storage();
    EXPECT_NO_THROW(qp.config->regularize->regularize_rhs(qp.config->regularize,
      qp.dims->regularize, qp.options->regularize, qp.memory->regularize_mem));
    EXPECT_NO_THROW(qp.config->regularize->correct_dual_sol(qp.config->regularize,
      qp.dims->regularize, qp.options->regularize, qp.memory->regularize_mem));
    EXPECT_EQ(raw, qp.raw_hessian_storage()); EXPECT_EQ(other, qp.non_hessian_storage());
    EXPECT_EQ(guard.events().size(), 1U);
  }
}

TEST(TerminalQpCurvatureGuardTest, PositiveReducedCurvatureAllowsIndefiniteStageBlocks)
{
  namespace fixture = curvature_guard_fixture;
  fixture::Fixture qp;
  qp.set_hessians(1.0, -2.0);
  for (int k = 0; k < 20; ++k) {
    std::vector<double> a(14 * 14, 0.0), b(14 * 4, 0.0);
    for (int j = 0; j < 14; ++j) {a[static_cast<std::size_t>(j + j * 14)] = 1.0;}
    qp.set_dynamics(k, a, b);
  }
  TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt();
  const auto observation = fixture::run_case("positive_reduced_indefinite_blocks", qp, guard);
  EXPECT_FALSE(guard.failed()); EXPECT_TRUE(observation.raw_hessians_unchanged);
  ASSERT_EQ(guard.events().size(), 1U);
  const auto & event = guard.events().front();
  EXPECT_TRUE(event.valid); EXPECT_FALSE(event.projected);
  EXPECT_DOUBLE_EQ(event.minimum_eigenvalue, 1.0);
  ASSERT_EQ(event.reduced_before.size(), 80U * 80U);
  for (int column = 0; column < 80; ++column) {
    for (int row = 0; row < 80; ++row) {
      EXPECT_DOUBLE_EQ(event.reduced_before[static_cast<std::size_t>(row + column * 80)],
        row == column ? 1.0 : 0.0);
    }
  }
}

TEST(TerminalQpCurvatureGuardTest, NegativeAndZeroCurvatureProjectAllStageBlocks)
{
  namespace fixture = curvature_guard_fixture;
  for (const double diagonal : {-0.75, 0.0}) {
    fixture::Fixture qp; qp.set_hessians(diagonal, diagonal);
    TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt();
    fixture::run_case(diagonal < 0.0 ? "negative_curvature" : "zero_curvature", qp, guard,
      diagonal == 0.0);
    EXPECT_FALSE(guard.failed()); ASSERT_EQ(guard.events().size(), 1U);
    const auto & event = guard.events().front();
    EXPECT_TRUE(event.valid); EXPECT_TRUE(event.projected);
    EXPECT_LE(event.minimum_eigenvalue, event.rho);
    EXPECT_GT(event.post_minimum_eigenvalue, 0.0);
    ASSERT_EQ(event.hessian_after.size(), 21U);
    ASSERT_EQ(event.reduced_after.size(), 80U * 80U);
    const auto actual = qp.hessians();
    EXPECT_EQ(event.hessian_after, actual);
    for (int k = 0; k <= 20; ++k) {
      const int nv = k < 20 ? 18 : 14;
      ASSERT_EQ(actual[static_cast<std::size_t>(k)].size(), static_cast<std::size_t>(nv * nv));
      for (int column = 0; column < nv; ++column) {
        for (int row = 0; row < nv; ++row) {
          EXPECT_NEAR(actual[static_cast<std::size_t>(k)][static_cast<std::size_t>(row + column * nv)],
            row == column ? 1.0e-4 : 0.0, 1.0e-12);
        }
      }
    }
  }
}

TEST(TerminalQpCurvatureGuardTest, NonfiniteDataAndFiniteInputOverflowFailBeforeWrites)
{
  namespace fixture = curvature_guard_fixture;
  for (const std::string name : {"nan_hessian", "inf_hessian", "nan_a", "inf_b",
      "finite_tangent_overflow", "finite_reduced_overflow"})
  {
    SCOPED_TRACE(name);
    fixture::Fixture qp;
    if (name == "nan_hessian" || name == "inf_hessian") {
      BLASFEO_DMATEL(&qp.qp->RSQrq[7], 5, 2) = name == "nan_hessian" ?
        std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity();
    } else if (name == "nan_a") {
      BLASFEO_DMATEL(&qp.qp->BAbt[4], 4 + 3, 7) = std::numeric_limits<double>::quiet_NaN();
    } else if (name == "inf_b") {
      BLASFEO_DMATEL(&qp.qp->BAbt[4], 2, 7) = std::numeric_limits<double>::infinity();
    } else {
      qp.set_scaled_identity_dynamics(name == "finite_tangent_overflow" ? 1.0e200 : 1.0e15);
    }
    TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt();
    fixture::expect_failed_without_writes(name, qp, guard);
  }
}

TEST(TerminalQpCurvatureGuardTest, MalformedInitialEqualityMappingFailsBeforeWrites)
{
  namespace fixture = curvature_guard_fixture;
  for (const std::string name : {"duplicate_idxe", "duplicate_idxb", "idxe_general_constraint", "idxe_out_of_range"}) {
    SCOPED_TRACE(name);
    fixture::Fixture qp;
    if (name == "duplicate_idxe") {qp.qp->idxe[0][13] = qp.qp->idxe[0][0];}
    else if (name == "duplicate_idxb") {qp.qp->idxb[0][13] = qp.qp->idxb[0][0];}
    else if (name == "idxe_general_constraint") {qp.qp->idxe[0][13] = qp.qp->dim->nb[0];}
    else {qp.qp->idxe[0][13] = qp.qp->dim->nb[0] + qp.qp->dim->ng[0];}
    TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt();
    fixture::expect_failed_without_writes(name, qp, guard);
  }
}

TEST(TerminalQpCurvatureGuardTest, InjectedFailureIsContainedAndBeginAttemptClearsIt)
{
  namespace fixture = curvature_guard_fixture;
  fixture::Fixture qp;
  TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt(true);
  fixture::expect_failed_without_writes("injected_failure", qp, guard);
  guard.begin_attempt();
  EXPECT_FALSE(guard.failed()); EXPECT_TRUE(guard.events().empty());
  const auto observation = fixture::run_case("after_injected_failure_reset", qp, guard);
  EXPECT_FALSE(guard.failed()); EXPECT_TRUE(observation.raw_hessians_unchanged);
  ASSERT_EQ(guard.events().size(), 1U);
  EXPECT_TRUE(guard.events().front().valid); EXPECT_FALSE(guard.events().front().projected);
}

TEST(TerminalQpCurvatureGuardTest, CapsulesAreIndependentAndDestructorRestoresNativeConfig)
{
  namespace fixture = curvature_guard_fixture;
  fixture::Fixture a, b;
  a.set_hessians(-0.75, -0.75);
  auto * const original_a = a.config->regularize;
  auto * const original_b = b.config->regularize;
  const auto callbacks_a = *original_a;
  const auto callbacks_b = *original_b;
  {
    TerminalQpCurvatureGuard guard_a(a.config, a.solver), guard_b(b.config, b.solver);
    ASSERT_TRUE(guard_a.enabled()); ASSERT_TRUE(guard_b.enabled());
    ASSERT_TRUE(guard_a.bindings_verified()); ASSERT_TRUE(guard_b.bindings_verified());
    EXPECT_NE(a.config->regularize, original_a); EXPECT_NE(b.config->regularize, original_b);
    EXPECT_NE(a.config->regularize, b.config->regularize);
    guard_a.begin_attempt(); guard_b.begin_attempt();
    fixture::run_case("capsule_a_project", a, guard_a, true);
    const auto observation_b = fixture::run_case("capsule_b_no_write", b, guard_b);
    ASSERT_EQ(guard_a.events().size(), 1U); ASSERT_EQ(guard_b.events().size(), 1U);
    EXPECT_TRUE(guard_a.events().front().projected); EXPECT_FALSE(guard_b.events().front().projected);
    EXPECT_FALSE(guard_a.failed()); EXPECT_FALSE(guard_b.failed());
    EXPECT_TRUE(observation_b.raw_hessians_unchanged);
    const auto b_hessian = b.raw_hessian_storage(); const auto b_other = b.non_hessian_storage();
    guard_a.begin_attempt(true);
    fixture::expect_failed_without_writes("capsule_a_injected_failure", a, guard_a);
    EXPECT_FALSE(guard_b.failed()); EXPECT_EQ(guard_b.events().size(), 1U);
    EXPECT_EQ(b_hessian, b.raw_hessian_storage()); EXPECT_EQ(b_other, b.non_hessian_storage());
  }
  EXPECT_EQ(a.config->regularize, original_a); EXPECT_EQ(b.config->regularize, original_b);
  EXPECT_EQ(std::memcmp(original_a, &callbacks_a, sizeof(callbacks_a)), 0);
  EXPECT_EQ(std::memcmp(original_b, &callbacks_b, sizeof(callbacks_b)), 0);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
#endif  // defined(TERMINAL_CURVATURE_GUARD) && TERMINAL_CURVATURE_GUARD

// Append after terminal_qp_curvature_guard_gtest_fragment.cpp in the same TU.
#if defined(TERMINAL_CURVATURE_GUARD) && TERMINAL_CURVATURE_GUARD
#include <array>

namespace aruco_precision_landing_cpp
{
namespace
{
TEST(TerminalQpCurvatureGuardTest, CurvatureThresholdBelowEqualAndAboveRhoIsExact)
{
  namespace fixture = curvature_guard_fixture;
  const double rho = 64.0 * std::numeric_limits<double>::epsilon() * 80.0;
  struct ThresholdCase
  {
    const char * name;
    double diagonal;
    bool projected;
  };
  const std::array<ThresholdCase, 3> cases{{
    {"threshold_below_rho", std::nextafter(rho, 0.0), true},
    {"threshold_equal_rho", rho, true},
    {"threshold_above_rho", std::nextafter(rho, std::numeric_limits<double>::infinity()), false}}};
  for (const auto & item : cases) {
    SCOPED_TRACE(item.name);
    fixture::Fixture qp;
    qp.set_hessians(item.diagonal, -2.0);
    for (int k = 0; k < 20; ++k) {
      std::vector<double> a(14 * 14, 0.0), b(14 * 4, 0.0);
      for (int j = 0; j < 14; ++j) {a[static_cast<std::size_t>(j + j * 14)] = 1.0;}
      qp.set_dynamics(k, a, b);
    }
    // B=0 and delta_z0=0 give Hred=lambda*I exactly; norm<1 fixes rho.
    TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt();
    const auto observation = fixture::run_case(item.name, qp, guard);
    EXPECT_FALSE(guard.failed());
    EXPECT_EQ(observation.raw_hessians_unchanged, !item.projected);
    ASSERT_EQ(guard.events().size(), 1U);
    const auto & event = guard.events().front();
    EXPECT_TRUE(event.valid); EXPECT_EQ(event.projected, item.projected);
    EXPECT_DOUBLE_EQ(event.minimum_eigenvalue, item.diagonal);
    EXPECT_DOUBLE_EQ(event.reduced_inf_norm, item.diagonal);
    EXPECT_DOUBLE_EQ(event.rho, rho);
    ASSERT_EQ(event.reduced_before.size(), 80U * 80U);
    for (int column = 0; column < 80; ++column) {
      for (int row = 0; row < 80; ++row) {
        EXPECT_DOUBLE_EQ(event.reduced_before[static_cast<std::size_t>(row + column * 80)],
          row == column ? item.diagonal : 0.0);
      }
    }
    EXPECT_DOUBLE_EQ(event.post_minimum_eigenvalue, item.projected ? 1.0e-4 : item.diagonal);
  }
}

TEST(TerminalQpCurvatureGuardTest, FiniteReducedEntriesWithOverflowingAbsoluteRowSumFailBeforeWrites)
{
  namespace fixture = curvature_guard_fixture;
  fixture::Fixture qp;
  qp.set_hessians(0.0, 0.0);
  for (int k = 0; k < 20; ++k) {
    std::vector<double> a(14 * 14, 0.0), b(14 * 4, 0.0);
    for (int j = 0; j < 14; ++j) {a[static_cast<std::size_t>(j + j * 14)] = 1.0;}
    for (int j = 0; j < 4; ++j) {b[static_cast<std::size_t>(j * 14)] = 1.0;}
    qp.set_dynamics(k, a, b);
  }
  // Terminal z[0]=sum of all 80 controls, hence Hred_ij=1e307 (finite),
  // while its absolute row sum is 80e307 and cannot yield a finite rho.
  BLASFEO_DMATEL(&qp.qp->RSQrq[20], 0, 0) = 1.0e307;
  TerminalQpCurvatureGuard guard(qp.config, qp.solver); guard.begin_attempt();
  fixture::expect_failed_without_writes("finite_absolute_row_sum_overflow", qp, guard);
  ASSERT_EQ(guard.events().size(), 1U);
  const auto & event = guard.events().front();
  EXPECT_NE(event.failure_reason.find("norm overflow"), std::string::npos);
  EXPECT_EQ(event.hessian_before.size(), 21U);
  EXPECT_EQ(event.dynamics_a.size(), 20U); EXPECT_EQ(event.dynamics_b.size(), 20U);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
#endif  // defined(TERMINAL_CURVATURE_GUARD) && TERMINAL_CURVATURE_GUARD

// Optional companion test for checked_run_backend's external-call exception guard.
// Append to terminal_nmpc_solver_test.cpp; uses its existing request_from_config helper.
namespace aruco_precision_landing_cpp
{
namespace
{
TEST(TerminalNmpcSolverTest, BackendHookExceptionRejectsAndClearsValidatedWarmHistory)
{
  const auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  TerminalNmpcSolver solver;
  const auto first = solver.solve(
    request_from_config(config, config.initial_state, config.initial_previous_control, 0));
  ASSERT_EQ(first.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << first.failure_reason;
  ASSERT_TRUE(first.candidate.has_value());
  const auto applied = first.candidate->u.front();
  TerminalNominalState plant_state;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    config.initial_state, applied, config.model,
    TerminalNominalModel::kNominalDtS, &plant_state, &reason)) << reason;
  const auto next_request = request_from_config(config, plant_state, applied, 1);
  ASSERT_TRUE(TerminalNmpcSolver::validate_request(next_request, &reason)) << reason;

  const auto failed = solver.diagnose_once(next_request,
    TerminalDiagnosticInitialization::kExistingWarm,
    [](const TerminalBackendInitialization &) {
      throw std::runtime_error("injected before_backend exception");
    });
  EXPECT_EQ(failed.semantic_status, TerminalSolveStatus::kSolverFailure);
  EXPECT_FALSE(failed.candidate.has_value());
  EXPECT_TRUE(failed.warm_start_accepted);
  EXPECT_FALSE(failed.solver_called);  // The hook threw before the real C backend invocation.
  EXPECT_FALSE(failed.raw_backend_status.has_value());
  EXPECT_TRUE(failed.attempts.empty());
  EXPECT_NE(failed.failure_reason.find("injected before_backend exception"), std::string::npos);

  // Resume the same unexecuted request; only a normal solve may produce its command.
  const auto recovered = solver.solve(next_request);
  EXPECT_FALSE(recovered.warm_start_accepted);
  EXPECT_NE(recovered.warm_start_reason.find("no previous validated"), std::string::npos);
  ASSERT_FALSE(recovered.attempts.empty());
  EXPECT_EQ(recovered.attempts.front().initialization, "RESET_COLD");
  ASSERT_EQ(recovered.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << recovered.failure_reason;
  EXPECT_TRUE(recovered.candidate.has_value());
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

// Append to terminal_nmpc_solver_test.cpp; uses its existing request_from_config helper.
// Runs real solver calls and the existing plant step; no fake backend status or candidate.
#if defined(TERMINAL_CURVATURE_GUARD) && TERMINAL_CURVATURE_GUARD
namespace aruco_precision_landing_cpp
{
namespace
{
TEST(TerminalNmpcSolverTest, RealBackendSuccessWithCallbackFaultRejectsAndClearsWarmHistory)
{
  const auto config =
    TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  TerminalNmpcSolver solver;
  const auto first_request =
    request_from_config(config, config.initial_state, config.initial_previous_control, 0);
  const auto first = solver.solve(first_request);
  ASSERT_EQ(first.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << first.failure_reason;
  ASSERT_TRUE(first.candidate.has_value());
  ASSERT_TRUE(first.raw_backend_status.has_value());
  ASSERT_EQ(*first.raw_backend_status, ACADOS_SUCCESS);

  // Advance only the first validated command. The fault request is adjacent and legal.
  const auto applied = first.candidate->u.front();
  TerminalNominalState plant_state;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    config.initial_state, applied, config.model,
    TerminalNominalModel::kNominalDtS, &plant_state, &reason)) << reason;
  const auto next_request = request_from_config(config, plant_state, applied, 1);
  ASSERT_TRUE(TerminalNmpcSolver::validate_request(next_request, &reason)) << reason;
  const auto plant_before_fault = TerminalNominalModel::pack_state(plant_state);

  const auto failed = solver.diagnose_curvature_failure(next_request);
  EXPECT_TRUE(failed.solver_called);
  EXPECT_TRUE(failed.warm_start_accepted);  // Demonstrates pre-fault validated history existed.
  ASSERT_TRUE(failed.raw_backend_status.has_value());
  // This static request must actually return raw0; the injected guard fault still rejects it.
  EXPECT_EQ(*failed.raw_backend_status, ACADOS_SUCCESS);
  EXPECT_EQ(failed.semantic_status, TerminalSolveStatus::kSolverFailure)
    << failed.failure_reason;
  EXPECT_FALSE(failed.candidate.has_value());
  ASSERT_EQ(failed.attempts.size(), 1U);  // Guard failure must not auto-retry into acceptance.
  EXPECT_EQ(failed.attempts.front().initialization, "EXISTING_WARM");
  EXPECT_TRUE(failed.attempts.front().curvature_guard_enabled);
  EXPECT_TRUE(failed.attempts.front().curvature_guard_failed);
  ASSERT_FALSE(failed.attempts.front().curvature_events.empty());
  EXPECT_FALSE(failed.attempts.front().curvature_events.front().valid);
  EXPECT_NE(failed.attempts.front().curvature_events.front().failure_reason.find("FAULT_INJECTION"),
    std::string::npos);

  // No failed command is applied, no sequence/time increment, and no explicit reset masks history.
  EXPECT_EQ((TerminalNominalModel::pack_state(plant_state) - plant_before_fault).norm(), 0.0);
  const auto recovered = solver.solve(next_request);
  EXPECT_FALSE(recovered.warm_start_accepted);
  EXPECT_NE(recovered.warm_start_reason.find("no previous validated"), std::string::npos);
  ASSERT_FALSE(recovered.attempts.empty());
  EXPECT_EQ(recovered.attempts.front().initialization, "RESET_COLD");
  EXPECT_FALSE(recovered.attempts.front().curvature_guard_failed);
  ASSERT_EQ(recovered.semantic_status, TerminalSolveStatus::kValidatedCandidate)
    << recovered.failure_reason;
  ASSERT_TRUE(recovered.raw_backend_status.has_value());
  EXPECT_EQ(*recovered.raw_backend_status, ACADOS_SUCCESS);
  EXPECT_TRUE(recovered.candidate.has_value());
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
#endif  // defined(TERMINAL_CURVATURE_GUARD) && TERMINAL_CURVATURE_GUARD

namespace aruco_precision_landing_cpp
{
namespace
{
TerminalSolveRequest observed_suffix_request(std::uint64_t source, std::uint64_t current)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  auto r = request_from_config(c, c.initial_state, c.initial_previous_control, 0);
  r.trajectory.known_synthetic = false;
  r.trajectory.prediction_contract = TerminalSyntheticDeckTrajectory::kObservedBoundedPredictionContract;
  r.trajectory.epoch_origin_s = r.trajectory.source_time_s = r.trajectory.evaluation_time_s = 1000. + .05 * source;
  for (std::size_t k = 0; k < 21; ++k) {r.trajectory.node_times_s[k] = static_cast<double>(k) / 20.;}
  r.observed_clock_grid = ContactObservedClockGrid{1000., source, current};
  r.initial_node_index = static_cast<int>(current - source); r.request_time_s = 1000. + .05 * current;
  r.fixed_terminal_time_s = r.trajectory.source_time_s + 1.; return r;
}
TEST(TerminalNmpcSolverTest, CertifiedObservedSuffixKeepsWholeOriginalGridAndSourceClock)
{
  for (std::uint64_t m = 0; m < 20; ++m) {
    auto r = observed_suffix_request(100, 100 + m); const auto original = r.trajectory;
    std::string why; EXPECT_EQ(TerminalNmpcSolver::active_horizon_steps(r), 20 - static_cast<int>(m));
    ASSERT_TRUE(TerminalNmpcSolver::validate_request(r, &why)) << why;
    EXPECT_EQ(r.trajectory.node_times_s, original.node_times_s); EXPECT_EQ(r.trajectory.nodes.size(), 21u);
    EXPECT_EQ(r.trajectory.source_time_s, 1005.); EXPECT_EQ(r.trajectory.evaluation_time_s, 1005.);
  }
  auto fresh = observed_suffix_request(100, 100); fresh.fixed_terminal_time_s.reset();
  EXPECT_TRUE(TerminalNmpcSolver::validate_request(fresh));
  auto delayed = observed_suffix_request(100, 101); delayed.fixed_terminal_time_s.reset();
  EXPECT_FALSE(TerminalNmpcSolver::validate_request(delayed));
}
TEST(TerminalNmpcSolverTest, ObservedSuffixMetadataCannotAuthorizeOtherContractsOrGuessCurrentTime)
{
  for (int mutation = 0; mutation < 7; ++mutation) {
    auto r = observed_suffix_request(100, 102);
    if (mutation == 0) {r.observed_clock_grid.reset();}
    if (mutation == 1) {r.trajectory.known_synthetic = true; r.trajectory.prediction_contract = "EXACT_SYNTHETIC_NODES";}
    if (mutation == 2) {r.observed_clock_grid->source_tick = 99;}
    if (mutation == 3) {r.observed_clock_grid->current_tick = 601;}
    if (mutation == 4) {r.request_time_s = std::nextafter(r.request_time_s, INFINITY);}
    if (mutation == 5) {r.observed_clock_grid->base_time_s = NAN;}
    if (mutation == 6) {r.trajectory.node_times_s[3] = std::nextafter(.15, INFINITY);}
    EXPECT_FALSE(TerminalNmpcSolver::validate_request(r)) << mutation;
  }
  auto exhausted = observed_suffix_request(100, 120);
  EXPECT_EQ(TerminalNmpcSolver::active_horizon_steps(exhausted), 0);
}
TEST(TerminalNmpcSolverTest, ObservedTimeAliasCoveredButFourGlobalEndAliasesCannotExtendH)
{
  auto r = observed_suffix_request(101, 102); std::string why;
  EXPECT_NE(r.request_time_s, r.trajectory.source_time_s + .05);
  ASSERT_TRUE(TerminalNmpcSolver::validate_request(r, &why)) << why;
  for (auto source : {463u, 468u, 473u, 478u}) {
    auto end = observed_suffix_request(source, source + 1);
    end.fixed_terminal_time_s = 1000. + .05 * (source + 20);
    EXPECT_GT(*end.fixed_terminal_time_s - end.trajectory.source_time_s, 1.);
    EXPECT_FALSE(TerminalNmpcSolver::validate_request(end));
  }
}
TEST(TerminalNmpcSolverTest, ObservedClockEnvelopeIsNotAnArbitraryNearTimeRule)
{
  const ContactObservedClockGrid grid{1000., 101, 102}; const double origin = 1005.05;
  EXPECT_TRUE(contact_observed_grid_start(grid, origin, 1005.1, 1));
  EXPECT_FALSE(contact_observed_grid_start(grid, origin, std::nextafter(1005.1, INFINITY), 1));
  EXPECT_TRUE(contact_observed_grid_point(grid, origin, 10, origin + .05));
  EXPECT_FALSE(contact_observed_grid_point(grid, origin, 10, origin + .050001));
  const int mode = std::fegetround(); ASSERT_EQ(std::fesetround(FE_UPWARD), 0);
  EXPECT_FALSE(contact_observed_time_covered(origin, .05, 1005.1));
  ASSERT_EQ(std::fesetround(mode), 0);
}
TEST(TerminalNmpcSolverTest, ObservedClockMetadataJsonIsExplicitAndNullPreservesOriginalBytes)
{
  auto r = observed_suffix_request(100, 100); r.fixed_terminal_time_s.reset();
  terminal_nmpc_replay::Snapshot snapshot; snapshot.request = r; snapshot.initialization_available = false;
  const std::filesystem::path path = "observed_clock_grid_with.json";
  const std::filesystem::path plain = "observed_clock_grid_without.json";
  terminal_nmpc_replay::write_snapshot_json(path, snapshot);
  std::ifstream with_file(path); std::string with((std::istreambuf_iterator<char>(with_file)), {}); with_file.close();
  snapshot.request.observed_clock_grid.reset(); terminal_nmpc_replay::write_snapshot_json(plain, snapshot);
  std::ifstream without_file(plain); const std::string without((std::istreambuf_iterator<char>(without_file)), {});
  without_file.close(); std::filesystem::remove(path); std::filesystem::remove(plain);
  const std::string field = ",\"observed_clock_grid\":{\"base_time_s\":1000,\"source_tick\":100,\"current_tick\":100}";
  const auto offset = with.find(field); ASSERT_NE(offset, std::string::npos);
  with.erase(offset, field.size()); EXPECT_EQ(with, without);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
