// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "acados_solver_terminal_smoke.h"

#include <acados/utils/types.h>
#include <acados_c/ocp_nlp_interface.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace
{
enum class SemanticStatus
{
  kConverged,
  kNotConverged,
  kSolverFailure,
  kInvalidInput,
  kEvidenceBackedInfeasible
};

const char * to_string(SemanticStatus status)
{
  switch (status) {
    case SemanticStatus::kConverged:
      return "CONVERGED";
    case SemanticStatus::kNotConverged:
      return "NOT_CONVERGED";
    case SemanticStatus::kSolverFailure:
      return "SOLVER_FAILURE";
    case SemanticStatus::kInvalidInput:
      return "INVALID_INPUT";
    case SemanticStatus::kEvidenceBackedInfeasible:
      return "EVIDENCE_BACKED_INFEASIBLE";
  }
  return "UNKNOWN";
}

SemanticStatus classify_status(
  bool input_valid, int raw_status, bool evidence_backed_infeasible)
{
  if (!input_valid) {
    return SemanticStatus::kInvalidInput;
  }
  if (evidence_backed_infeasible && raw_status != ACADOS_SUCCESS) {
    return SemanticStatus::kEvidenceBackedInfeasible;
  }
  if (raw_status == ACADOS_SUCCESS) {
    return SemanticStatus::kConverged;
  }
  if (raw_status == ACADOS_MAXITER || raw_status == ACADOS_MINSTEP) {
    return SemanticStatus::kNotConverged;
  }
  return SemanticStatus::kSolverFailure;
}

struct SolveResult
{
  SemanticStatus semantic_status{SemanticStatus::kSolverFailure};
  bool solver_called{false};
  std::optional<int> raw_status;
  std::optional<double> first_control;
  std::optional<double> terminal_state;
  int sqp_iterations{-1};
  double elapsed_ms{0.0};
};

class Solver
{
public:
  Solver()
  {
    capsule_ = terminal_smoke_acados_create_capsule();
    if (capsule_ == nullptr) {
      throw std::runtime_error("terminal_smoke_acados_create_capsule returned null");
    }
    const int status = terminal_smoke_acados_create(capsule_);
    if (status != 0) {
      terminal_smoke_acados_free_capsule(capsule_);
      capsule_ = nullptr;
      throw std::runtime_error("terminal_smoke_acados_create failed");
    }
  }

  ~Solver()
  {
    if (capsule_ != nullptr) {
      terminal_smoke_acados_free(capsule_);
      terminal_smoke_acados_free_capsule(capsule_);
    }
  }

  Solver(const Solver &) = delete;
  Solver & operator=(const Solver &) = delete;

  terminal_smoke_solver_capsule * capsule() {return capsule_;}

private:
  terminal_smoke_solver_capsule * capsule_{nullptr};
};

void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void set_initial_condition(terminal_smoke_solver_capsule * capsule, double x0)
{
  auto * config = terminal_smoke_acados_get_nlp_config(capsule);
  auto * dims = terminal_smoke_acados_get_nlp_dims(capsule);
  auto * input = terminal_smoke_acados_get_nlp_in(capsule);
  ocp_nlp_constraints_model_set(config, dims, input, 0, "lbx", &x0);
  ocp_nlp_constraints_model_set(config, dims, input, 0, "ubx", &x0);
}

void set_terminal_constraint_mode(
  terminal_smoke_solver_capsule * capsule, bool contradictory)
{
  auto * config = terminal_smoke_acados_get_nlp_config(capsule);
  auto * dims = terminal_smoke_acados_get_nlp_dims(capsule);
  auto * input = terminal_smoke_acados_get_nlp_in(capsule);
  constexpr int kTerminalStage = 5;
  double lower[2];
  double upper[2];
  if (contradictory) {
    // Each interval is valid, but together they require x_N >= 1 and x_N <= 0.
    lower[0] = 1.0;
    upper[0] = 10.0;
    lower[1] = -10.0;
    upper[1] = 0.0;
  } else {
    lower[0] = lower[1] = -10.0;
    upper[0] = upper[1] = 10.0;
  }
  ocp_nlp_constraints_model_set(config, dims, input, kTerminalStage, "lh", lower);
  ocp_nlp_constraints_model_set(config, dims, input, kTerminalStage, "uh", upper);
}

void initialize_cold_guess(terminal_smoke_solver_capsule * capsule, double x0)
{
  auto * config = terminal_smoke_acados_get_nlp_config(capsule);
  auto * dims = terminal_smoke_acados_get_nlp_dims(capsule);
  auto * output = terminal_smoke_acados_get_nlp_out(capsule);
  double u = 0.0;
  for (int stage = 0; stage < 5; ++stage) {
    double x = x0 * (1.0 - static_cast<double>(stage) / 5.0);
    ocp_nlp_out_set(config, dims, output, stage, "x", &x);
    ocp_nlp_out_set(config, dims, output, stage, "u", &u);
  }
  double terminal_x = 0.0;
  ocp_nlp_out_set(config, dims, output, 5, "x", &terminal_x);
}

SolveResult solve_case(
  terminal_smoke_solver_capsule * capsule, double x0, bool cold,
  bool contradictory)
{
  SolveResult result;
  if (!std::isfinite(x0)) {
    result.semantic_status = SemanticStatus::kInvalidInput;
    return result;
  }

  if (cold) {
    const int reset_status = terminal_smoke_acados_reset(capsule, 1);
    if (reset_status != 0) {
      result.solver_called = true;
      result.raw_status = reset_status;
      result.semantic_status = SemanticStatus::kSolverFailure;
      return result;
    }
    initialize_cold_guess(capsule, x0);
  }
  set_initial_condition(capsule, x0);
  set_terminal_constraint_mode(capsule, contradictory);

  const auto start = std::chrono::steady_clock::now();
  const int raw_status = terminal_smoke_acados_solve(capsule);
  const auto stop = std::chrono::steady_clock::now();
  result.elapsed_ms =
    std::chrono::duration<double, std::milli>(stop - start).count();
  result.solver_called = true;
  result.raw_status = raw_status;

  auto * config = terminal_smoke_acados_get_nlp_config(capsule);
  auto * dims = terminal_smoke_acados_get_nlp_dims(capsule);
  auto * output = terminal_smoke_acados_get_nlp_out(capsule);
  auto * solver = terminal_smoke_acados_get_nlp_solver(capsule);
  ocp_nlp_get(config, solver, "sqp_iter", &result.sqp_iterations);

  double terminal_x = std::numeric_limits<double>::quiet_NaN();
  ocp_nlp_out_get(config, dims, output, 5, "x", &terminal_x);
  if (std::isfinite(terminal_x)) {
    result.terminal_state = terminal_x;
  }

  bool infeasibility_certificate = false;
  if (contradictory && std::isfinite(terminal_x)) {
    const double violation_ge_one = std::max(1.0 - terminal_x, 0.0);
    const double violation_le_zero = std::max(terminal_x, 0.0);
    infeasibility_certificate =
      std::max(violation_ge_one, violation_le_zero) >= 0.5 - 1e-9;
  }
  result.semantic_status =
    classify_status(true, raw_status, infeasibility_certificate);

  // Never expose a control as valid unless the real solver reports success.
  if (raw_status == ACADOS_SUCCESS) {
    double u0 = std::numeric_limits<double>::quiet_NaN();
    ocp_nlp_out_get(config, dims, output, 0, "u", &u0);
    if (std::isfinite(u0)) {
      result.first_control = u0;
    }
  }
  return result;
}

void print_result(const std::string & name, const SolveResult & result)
{
  std::cout << std::fixed << std::setprecision(9)
            << name << ": semantic=" << to_string(result.semantic_status)
            << " solver_called=" << (result.solver_called ? "true" : "false")
            << " raw_status=";
  if (result.raw_status) {
    std::cout << *result.raw_status;
  } else {
    std::cout << "N/A";
  }
  std::cout << " sqp_iter=" << result.sqp_iterations
            << " solve_ms=" << result.elapsed_ms
            << " u0=";
  if (result.first_control) {
    std::cout << *result.first_control;
  } else {
    std::cout << "INVALID";
  }
  std::cout << " xN=";
  if (result.terminal_state) {
    std::cout << *result.terminal_state;
  } else {
    std::cout << "N/A";
  }
  std::cout << '\n';
}

}  // namespace

int main()
{
  try {
    require(
      classify_status(false, ACADOS_SUCCESS, false) == SemanticStatus::kInvalidInput,
      "invalid input status mapping collapsed");
    require(
      classify_status(true, ACADOS_MAXITER, false) == SemanticStatus::kNotConverged,
      "max-iteration status mapping collapsed");
    require(
      classify_status(true, ACADOS_QP_FAILURE, false) == SemanticStatus::kSolverFailure,
      "solver failure status mapping collapsed");
    require(
      classify_status(true, ACADOS_MAXITER, true) ==
      SemanticStatus::kEvidenceBackedInfeasible,
      "evidence-backed infeasible status mapping collapsed");

    Solver solver;
    const SolveResult cold = solve_case(solver.capsule(), 0.4, true, false);
    print_result("nominal_cold", cold);
    require(cold.raw_status && *cold.raw_status == ACADOS_SUCCESS, "cold solve did not converge");
    require(cold.first_control.has_value(), "cold solve produced no valid control");

    const SolveResult warm = solve_case(solver.capsule(), 0.4, false, false);
    print_result("nominal_warm", warm);
    require(warm.raw_status && *warm.raw_status == ACADOS_SUCCESS, "warm solve did not converge");
    require(warm.first_control.has_value(), "warm solve produced no valid control");

    const SolveResult repeat_a = solve_case(solver.capsule(), 0.4, true, false);
    const SolveResult repeat_b = solve_case(solver.capsule(), 0.4, true, false);
    print_result("repeat_a", repeat_a);
    print_result("repeat_b", repeat_b);
    require(
      repeat_a.raw_status == repeat_b.raw_status &&
      repeat_a.first_control && repeat_b.first_control &&
      repeat_a.terminal_state && repeat_b.terminal_state,
      "repeated solve did not preserve comparable outputs");
    require(
      std::abs(*repeat_a.first_control - *repeat_b.first_control) <= 1e-14 &&
      std::abs(*repeat_a.terminal_state - *repeat_b.terminal_state) <= 1e-14,
      "exact repeated cold solve is not deterministic");

    const SolveResult perturbed = solve_case(solver.capsule(), 0.405, true, false);
    print_result("perturbed_x0", perturbed);
    require(
      perturbed.raw_status && *perturbed.raw_status == ACADOS_SUCCESS &&
      perturbed.first_control.has_value(),
      "slightly perturbed initial state did not converge");

    const SolveResult invalid = solve_case(
      solver.capsule(), std::numeric_limits<double>::quiet_NaN(), true, false);
    print_result("invalid_nonfinite", invalid);
    require(
      invalid.semantic_status == SemanticStatus::kInvalidInput &&
      !invalid.solver_called && !invalid.raw_status && !invalid.first_control,
      "non-finite input was not rejected before solver entry");

    const SolveResult contradictory = solve_case(solver.capsule(), 0.4, true, true);
    print_result("contradictory_terminal_constraints", contradictory);
    require(
      contradictory.raw_status.has_value() &&
      *contradictory.raw_status != ACADOS_SUCCESS,
      "mutually contradictory valid terminal constraints unexpectedly reported success");
    require(
      contradictory.semantic_status == SemanticStatus::kEvidenceBackedInfeasible,
      "contradictory constraints were not kept distinct as evidence-backed infeasible");
    require(
      !contradictory.first_control.has_value(),
      "failed/infeasible solve exposed a control as valid");

    std::cout
      << "PASS: real acados C/C++ smoke completed; timings are TOOLCHAIN_SMOKE_ONLY, "
      << "not production realtime qualification.\n";
    return EXIT_SUCCESS;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return EXIT_FAILURE;
  }
}
