// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "terminal_nmpc_snapshot.hpp"
#include "acados_solver_terminal_landing.h"

#include <acados/ocp_nlp/ocp_nlp_sqp.h>
#include <acados/ocp_qp/ocp_qp_partial_condensing.h>
#include <acados/ocp_qp/ocp_qp_hpipm.h>
#include <hpipm_d_part_cond.h>
#include <acados/ocp_nlp/ocp_nlp_reg_noreg.h>
#include <acados/ocp_nlp/ocp_nlp_reg_project.h>
#include <acados/ocp_nlp/ocp_nlp_constraints_bgh.h>
#include <acados/ocp_nlp/ocp_nlp_cost_nls.h>
#include <acados/ocp_nlp/ocp_nlp_dynamics_disc.h>
#include <acados_c/ocp_nlp_interface.h>
#include <blasfeo_d_aux.h>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <vector>
#include <dlfcn.h>
#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace apl = aruco_precision_landing_cpp;
namespace replay = aruco_precision_landing_cpp::terminal_nmpc_replay;
namespace
{
void require(bool value, const std::string & message)
{
  if (!value) {throw std::runtime_error(message);}
}
template<typename Values>
void json_numbers(std::ostream & stream, const Values & values)
{
  stream << '[';
  bool first = true;
  for (double value : values) {
    require(std::isfinite(value), "nonfinite derivative-only diagnostic output");
    if (!first) {stream << ',';} first = false; stream << value;
  }
  stream << ']';
}
std::vector<double> unpack_vector(blasfeo_dvec * value, int size, double sign = 1.0)
{
  std::vector<double> result(static_cast<std::size_t>(size));
  blasfeo_unpack_dvec(size, value, 0, result.data(), 1);
  for (double & item : result) {item *= sign;}
  return result;
}

// 原结果必须先落盘。独立 capsule 只做函数/导数求值，绝不调用 solve/QP/update_variables。
void write_final_backend_evaluation(
  const std::filesystem::path & path, const apl::TerminalBackendAttempt & attempt)
{
  require(!std::filesystem::exists(path), "refuse to overwrite backend evaluation evidence");
  const auto start = std::chrono::steady_clock::now();
  auto destroy = [](terminal_landing_solver_capsule * capsule) {
      if (capsule != nullptr) {
        terminal_landing_acados_free(capsule);
        terminal_landing_acados_free_capsule(capsule);
      }
    };
  auto * allocated = terminal_landing_acados_create_capsule();
  require(allocated != nullptr, "evaluation capsule allocation failed");
  if (terminal_landing_acados_create(allocated) != 0) {
    terminal_landing_acados_free_capsule(allocated);
    throw std::runtime_error("evaluation capsule create failed");
  }
  std::unique_ptr<terminal_landing_solver_capsule, decltype(destroy)> holder(allocated, destroy);
  auto * capsule = holder.get();
  auto * config = terminal_landing_acados_get_nlp_config(capsule);
  auto * dims = terminal_landing_acados_get_nlp_dims(capsule);
  auto * input = terminal_landing_acados_get_nlp_in(capsule);
  auto * output = terminal_landing_acados_get_nlp_out(capsule);
  auto * solver = terminal_landing_acados_get_nlp_solver(capsule);
  apl::TerminalQpCurvatureGuard curvature_guard(config, solver);
  curvature_guard.begin_attempt();
  auto * sqp_options = static_cast<ocp_nlp_sqp_opts *>(terminal_landing_acados_get_nlp_opts(capsule));
  require(!sqp_options->eval_residual_at_max_iter && sqp_options->max_iter == 100,
    "evaluation configuration differs from frozen max-iteration semantics");
  const auto & captured = attempt.final_iterate;
  ocp_nlp_constraints_model_set(config, dims, input, 0, "lbx",
    const_cast<double *>(attempt.initial.z[0].data()));
  ocp_nlp_constraints_model_set(config, dims, input, 0, "ubx",
    const_cast<double *>(attempt.initial.z[0].data()));
  for (int stage = 0; stage <= 20; ++stage) {
    const auto k = static_cast<std::size_t>(stage);
    require(dims->nx[stage] == 14 && dims->nu[stage] == (stage < 20 ? 4 : 0) &&
      dims->ns[stage] == 0 && dims->nz[stage] == 0, "unexpected evaluation variable layout");
    require(terminal_landing_acados_update_params(capsule, stage,
      const_cast<double *>(captured.submitted_runtime_parameters[k].data()), 54) == 0,
      "evaluation parameter copy failed");
    ocp_nlp_out_set(config, dims, output, stage, "x", const_cast<double *>(captured.z[k].data()));
    const int nlam = ocp_nlp_dims_get_from_attr(config, dims, output, stage, "lam");
    require(captured.lam[k].size() == static_cast<std::size_t>(nlam), "lam layout mismatch");
    ocp_nlp_out_set(config, dims, output, stage, "lam", const_cast<double *>(captured.lam[k].data()));
    if (stage < 20) {
      require(captured.pi[k].size() == 14U, "pi layout mismatch");
      ocp_nlp_out_set(config, dims, output, stage, "u", const_cast<double *>(captured.u[k].data()));
      ocp_nlp_out_set(config, dims, output, stage, "pi", const_cast<double *>(captured.pi[k].data()));
    }
  }
  // 以下符号和结构均来自固定版本源码。eval_residuals 单独调用并不更新 Jacobian。
  auto * memory = static_cast<ocp_nlp_sqp_memory *>(solver->mem)->nlp_mem;
  auto * work = static_cast<ocp_nlp_sqp_workspace *>(solver->work)->nlp_work;
  auto * options = sqp_options->nlp_opts;
  require(memory->compute_hess && !options->with_adaptive_levenberg_marquardt &&
    options->levenberg_marquardt == 1.0e-6, "unexpected Hessian/LM evaluation configuration");
  ocp_nlp_alias_memory_to_submodules(config, dims, input, output, options, memory, work);
  ocp_nlp_initialize_submodules(config, dims, input, output, options, memory, work);
  ocp_nlp_approximate_qp_matrices(config, dims, input, output, options, memory, work);
  ocp_nlp_add_levenberg_marquardt_term(config, dims, input, output, options, memory, work, 0.0, 0);
  ocp_nlp_approximate_qp_vectors_sqp(config, dims, input, output, options, memory, work);
  ocp_nlp_eval_residuals(solver, input, output);
  ocp_nlp_eval_cost(solver, input, output);

  auto after = captured;
  for (int stage = 0; stage <= 20; ++stage) {
    const auto k = static_cast<std::size_t>(stage);
    ocp_nlp_out_get(config, dims, output, stage, "x", after.z[k].data());
    ocp_nlp_out_get(config, dims, output, stage, "lam", after.lam[k].data());
    if (stage < 20) {
      ocp_nlp_out_get(config, dims, output, stage, "u", after.u[k].data());
      ocp_nlp_out_get(config, dims, output, stage, "pi", after.pi[k].data());
    }
  }
  require(replay::encode_initialization(captured) == replay::encode_initialization(after),
    "derivative-only evaluation altered primal/dual output");
  std::ofstream stream(path);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream << std::setprecision(std::numeric_limits<double>::max_digits10);
  stream << "{\"schema\":\"terminal-final-iterate-backend-evaluation-v1\","
         << "\"solver_calls\":0,\"iterate_updates\":0,\"primal_dual_bitwise_unchanged\":true,"
         << "\"original_raw_status\":" << attempt.raw_status << ",\"residuals\":";
  std::array<double, 4> residuals{};
  const char * names[] = {"res_stat", "res_eq", "res_ineq", "res_comp"};
  for (int i = 0; i < 4; ++i) {ocp_nlp_get(config, solver, names[i], &residuals[i]);}
  json_numbers(stream, residuals);
  double cost = 0.0; ocp_nlp_get(config, solver, "cost_value", &cost);
  Dl_info library{};
  require(dladdr(reinterpret_cast<void *>(&terminal_landing_acados_solve), &library) != 0,
    "evaluation loaded library identity unavailable");
  // 读取真实typed运行时配置，生成JSON不能替代实际HPIPM凝聚路径证据。
  const auto * qp_options = static_cast<const ocp_qp_xcond_solver_opts *>(options->qp_solver_opts);
  const auto * cond_options = static_cast<const ocp_qp_partial_condensing_opts *>(qp_options->xcond_opts);
  const auto * ipm_options = static_cast<const ocp_qp_hpipm_opts *>(qp_options->qp_solver_opts);
  stream << ",\"runtime_cond_ric_alg\":" << cond_options->ric_alg
         << ",\"runtime_qp_ric_alg\":" << ipm_options->hpipm_opts->square_root_alg
         << ",\"runtime_cond_N\":" << cond_options->N2
         << ",\"runtime_regularization\":" << terminal_landing_acados_get_nlp_plan(capsule)->regularization
         << ",\"runtime_cond_blocks\":[";
  for (int block = 0; block <= cond_options->N2; ++block) {
    if (block) {stream << ',';}
    const auto & arg = cond_options->hpipm_pcond_opts->cond_arg[block];
    stream << "{\"square_root_alg\":" << arg.square_root_alg
           << ",\"cond_last_stage\":" << arg.cond_last_stage << '}';
  }
  stream << ']';
  stream << ",\"runtime_nlp_tolerances\":";
  json_numbers(stream, std::array<double, 4>{sqp_options->tol_stat, sqp_options->tol_eq,
    sqp_options->tol_ineq, sqp_options->tol_comp});
  stream << ",\"runtime_qp_tolerances\":";
  json_numbers(stream, std::array<double, 4>{ipm_options->hpipm_opts->res_g_max,
    ipm_options->hpipm_opts->res_b_max, ipm_options->hpipm_opts->res_d_max,
    ipm_options->hpipm_opts->res_m_max});
  stream << ",\"evaluated_cost\":" << cost << ",\"lm\":" << options->levenberg_marquardt
         << ",\"loaded_landing_library\":" << std::quoted(library.dli_fname)
         << ",\"acados_infty\":" << ACADOS_INFTY << ",\"stages\":[";
  for (int stage = 0; stage <= 20; ++stage) {
    if (stage) {stream << ',';}
    const int size = dims->nu[stage] + dims->nx[stage];
    const auto * constraint_dims = static_cast<const ocp_nlp_constraints_bgh_dims *>(dims->constraints[stage]);
    const auto * constraint_model = static_cast<const ocp_nlp_constraints_bgh_model *>(input->constraints[stage]);
    require(constraint_dims->ng == 0 && constraint_dims->nbu == 0 && constraint_dims->ns == 0,
      "unexpected constraint blocks: cannot infer multiplier order");
    stream << "{\"nu\":" << dims->nu[stage] << ",\"nx\":" << dims->nx[stage]
           << ",\"nh\":" << constraint_dims->nh << ",\"nbx\":" << constraint_dims->nbx
           << ",\"nbu\":" << constraint_dims->nbu << ",\"ng\":" << constraint_dims->ng
           << ",\"ns\":" << constraint_dims->ns
           << ",\"lambda_order\":\"lb_z,lh,ub_z,uh\""
           << ",\"constraint_function_bound\":" << (constraint_model->nl_constr_h_fun ? "true" : "false")
           << ",\"constraint_jacobian_bound\":" << (constraint_model->nl_constr_h_fun_jac ? "true" : "false")
           << ",\"lm_scaling\":" << (stage < 20 ? input->Ts[stage] : 1.0);
    const auto * cost_options = static_cast<const ocp_nlp_cost_nls_opts *>(options->cost[stage]);
    const auto * constraint_options = static_cast<const ocp_nlp_constraints_bgh_opts *>(options->constraints[stage]);
    stream << ",\"cost_gauss_newton_hess\":" << (cost_options->gauss_newton_hess ? "true" : "false")
           << ",\"constraint_compute_hess\":" << constraint_options->compute_hess
           << ",\"constraint_hessian_bound\":" << (constraint_model->nl_constr_h_fun_jac_hess ? "true" : "false");
    if (stage < 20) {
      const auto * dynamics_options = static_cast<const ocp_nlp_dynamics_disc_opts *>(options->dynamics[stage]);
      stream << ",\"dynamics_compute_hess\":" << dynamics_options->compute_hess;
    }
    stream << ",\"stationarity\":";
    json_numbers(stream, unpack_vector(&memory->nlp_res->res_stat[stage], size));
    stream << ",\"cost_gradient\":";
    json_numbers(stream, unpack_vector(&memory->cost_grad[stage], size));
    stream << ",\"dynamics_gradient\":";
    json_numbers(stream, unpack_vector(&memory->dyn_adj[stage], size, -1.0));
    stream << ",\"inequality_gradient_including_bounds\":";
    json_numbers(stream, unpack_vector(&memory->ineq_adj[stage], size, -1.0));
    stream << ",\"inequality_mask\":";
    json_numbers(stream, unpack_vector(&memory->qp_in->d_mask[stage], 2 * dims->ni[stage]));
    std::vector<double> hessian(static_cast<std::size_t>(size * size));
    blasfeo_unpack_dmat(size, size, &memory->qp_in->RSQrq[stage], 0, 0, hessian.data(), size);
    for (int column = 0; column < size; ++column) {
      for (int row = 0; row < column; ++row) {
        hessian[static_cast<std::size_t>(row + column * size)] =
          hessian[static_cast<std::size_t>(column + row * size)];
      }
    }
    stream << ",\"hessian_with_lm_column_major\":"; json_numbers(stream, hessian);
    if (stage < 20) {
      std::vector<double> a(14 * 14), b(14 * 4);
      ocp_nlp_get_at_stage(config, dims, solver, stage, "A", a.data());
      ocp_nlp_get_at_stage(config, dims, solver, stage, "B", b.data());
      stream << ",\"a_column_major\":"; json_numbers(stream, a);
      stream << ",\"b_column_major\":"; json_numbers(stream, b);
    }
    stream << '}';
  }
  stream << ']';
  // PROJECT仅作用于QP近似；原NLP导数在上方完整保存，另核对其余数据未被修改。
  const auto non_hessian_data = [&]() {
      std::vector<double> values;
      const auto append = [&](const std::vector<double> & data) {
          values.insert(values.end(), data.begin(), data.end());
        };
      for (int stage = 0; stage <= 20; ++stage) {
        const int size = dims->nu[stage] + dims->nx[stage];
        append(unpack_vector(&memory->qp_in->rqz[stage], size));
        append(unpack_vector(&memory->qp_in->d[stage], 2 * dims->ni[stage]));
        append(unpack_vector(&memory->nlp_res->res_stat[stage], size));
        const int ng = memory->qp_in->dim->ng[stage];
        std::vector<double> dc(static_cast<std::size_t>(size * ng));
        blasfeo_unpack_dmat(size, ng, &memory->qp_in->DCt[stage], 0, 0, dc.data(), size);
        append(dc);
        if (stage < 20) {
          append(unpack_vector(&memory->qp_in->b[stage], 14));
          std::vector<double> dynamics(static_cast<std::size_t>((size + 1) * 14));
          blasfeo_unpack_dmat(size + 1, 14, &memory->qp_in->BAbt[stage], 0, 0,
            dynamics.data(), size + 1);
          append(dynamics);
        }
      }
      return values;
    };
  const auto before_regularization = non_hessian_data();
  const auto method = terminal_landing_acados_get_nlp_plan(capsule)->regularization;
  ocp_nlp_reg_config expected_regularization{};
  if (method == PROJECT) {
    ocp_nlp_reg_project_config_initialize_default(&expected_regularization);
    const auto * reg_options = static_cast<const ocp_nlp_reg_project_opts *>(options->regularize);
    stream << ",\"runtime_reg_epsilon\":" << reg_options->epsilon;
  } else {
    require(method == NO_REGULARIZE, "unqualified regularization method");
    ocp_nlp_reg_noreg_config_initialize_default(&expected_regularization);
  }
  const bool callbacks_bound = curvature_guard.enabled() ? curvature_guard.bindings_verified() :
    config->regularize->regularize == expected_regularization.regularize &&
    config->regularize->regularize_rhs == expected_regularization.regularize_rhs &&
    config->regularize->regularize_lhs == expected_regularization.regularize_lhs;
  require(callbacks_bound, "regularization callback identity mismatch");
  config->regularize->regularize(config->regularize, dims->regularize,
    options->regularize, memory->regularize_mem);
  require(!curvature_guard.failed(), "zero-solve curvature guard failed");
  // guard/native PROJECT调用后再次读出原primal/dual，不能沿用调用前的保持声明。
  for (int stage = 0; stage <= 20; ++stage) {
    const auto k = static_cast<std::size_t>(stage);
    ocp_nlp_out_get(config, dims, output, stage, "x", after.z[k].data());
    ocp_nlp_out_get(config, dims, output, stage, "lam", after.lam[k].data());
    if (stage < 20) {
      ocp_nlp_out_get(config, dims, output, stage, "u", after.u[k].data());
      ocp_nlp_out_get(config, dims, output, stage, "pi", after.pi[k].data());
    }
  }
  require(replay::encode_initialization(captured) == replay::encode_initialization(after),
    "curvature regularization altered primal/dual output");
  stream << ",\"curvature_guard_enabled\":" << (curvature_guard.enabled() ? "true" : "false");
  stream << ",\"curvature_guard_bindings_verified\":" << (curvature_guard.bindings_verified() ? "true" : "false");
  stream << ",\"curvature_events\":"; replay::write_curvature_events_json(stream, curvature_guard.events());
  const bool unchanged = before_regularization == non_hessian_data();
  require(unchanged, "regularization changed non-Hessian QP/NLP data");
  stream << ",\"regularization_callbacks_bound\":true,"
         << "\"regularization_preserves_non_hessian_data\":true,"
         << "\"regularized_hessian_by_stage\":[";
  for (int stage = 0; stage <= 20; ++stage) {
    if (stage) {stream << ',';}
    const int size = dims->nu[stage] + dims->nx[stage];
    std::vector<double> hessian(static_cast<std::size_t>(size * size));
    blasfeo_unpack_dmat(size, size, &memory->qp_in->RSQrq[stage], 0, 0, hessian.data(), size);
    for (int column = 0; column < size; ++column) {
      for (int row = 0; row < column; ++row) {
        hessian[static_cast<std::size_t>(row + column * size)] =
          hessian[static_cast<std::size_t>(column + row * size)];
      }
    }
    json_numbers(stream, hessian);
  }
  stream << "],\"diagnostic_elapsed_s\":" << std::chrono::duration<double>(
    std::chrono::steady_clock::now() - start).count() << "}\n";
}

void persist_with_evaluations(
  const std::filesystem::path & directory, const std::string & label,
  const apl::TerminalSolveResult & result)
{
  // 原始 status/缓存残差先落盘，末态求值另存，失败输出绝不进入 warm history。
  replay::write_result_json(directory / (label + ".json"), result);
  for (std::size_t i = 0; i < result.attempts.size(); ++i) {
    write_final_backend_evaluation(directory / (label + "_attempt_" +
      std::to_string(i) + "_final_backend.json"), result.attempts[i]);
  }
}

void print_result(const std::string & name, const apl::TerminalSolveResult & result)
{
  std::cout << name << " semantic=" << apl::TerminalNmpcSolver::status_string(result.semantic_status)
            << " candidate=" << (result.candidate ? "present" : "none")
            << " total_s=" << result.elapsed_s << " attempts=" << result.attempts.size() << '\n';
  for (const auto & a : result.attempts) {
    double alpha_min = 1.0;
    for (std::size_t i = 1; i < a.statistics.size(); ++i) {alpha_min = std::min(alpha_min, a.statistics[i][7]);}
    std::cout << "  init=" << a.initialization << " raw=" << a.raw_status
              << " sqp=" << a.sqp_iterations << " residuals=";
    for (double value : a.residuals) {std::cout << value << ',';}
    std::cout << " qp_status=" << a.qp_status << " qp_iter=" << a.qp_iterations
              << " alpha_min=" << alpha_min << " cost=" << a.evaluated_cost << '\n';
  }
}
void rebuild_prefix(
  apl::TerminalNmpcSolver & solver, const replay::Snapshot & snapshot,
  const std::filesystem::path & directory, const std::string & label)
{
  require(snapshot.prefix_requests.size() == snapshot.prefix_candidates.size(), "prefix size mismatch");
  for (std::size_t i = 0; i < snapshot.prefix_requests.size(); ++i) {
    // These are distinct historical requests, never continued target-failure iterates.
    const auto result = solver.diagnose_once(
      snapshot.prefix_requests[i], i == 0 ?
      apl::TerminalDiagnosticInitialization::kResetCold :
      apl::TerminalDiagnosticInitialization::kExistingWarm);
    replay::write_result_json(directory / (label + "_prefix_" + std::to_string(i) + ".json"), result);
    print_result(label + "_prefix_" + std::to_string(i), result);
    require(result.semantic_status == apl::TerminalSolveStatus::kValidatedCandidate && result.candidate,
      "historical prefix no longer validates; target input must not be regenerated");
    require(replay::encode_candidate(*result.candidate) == replay::encode_candidate(snapshot.prefix_candidates[i]),
      "historical prefix differs bitwise from snapshot; stop instead of silently replacing it");
  }
}
void run_comparisons(
  apl::TerminalNmpcSolver & warm_solver, const replay::Snapshot & snapshot,
  const apl::TerminalSolveResult & warm, const std::filesystem::path & directory)
{
  require(warm.attempts.size() == 1, "A must be exactly one target attempt");
  replay::write_result_json(directory / "A_existing_warm.json", warm);
  print_result("A_existing_warm", warm);
  // Persist A before resetting this very same capsule for B.
  warm_solver.reset();
  const auto reset_cold = warm_solver.diagnose_once(
    snapshot.request, apl::TerminalDiagnosticInitialization::kResetCold);
  replay::write_result_json(directory / "B_reset_cold.json", reset_cold);
  print_result("B_reset_cold", reset_cold);

  apl::TerminalNmpcSolver fresh_solver;
  const auto fresh_cold = fresh_solver.diagnose_once(
    snapshot.request, apl::TerminalDiagnosticInitialization::kResetCold);
  replay::write_result_json(directory / "C_fresh_cold.json", fresh_cold);
  print_result("C_fresh_cold", fresh_cold);
  require(reset_cold.attempts.size() == 1 && fresh_cold.attempts.size() == 1, "B/C must each call once");
  const bool identical_initialization = replay::encode_initialization(reset_cold.attempts[0].initial) ==
    replay::encode_initialization(fresh_cold.attempts[0].initial);
  require(identical_initialization, "B/C cold initializations differ");
  const auto & b = reset_cold.attempts.front();
  const auto & c = fresh_cold.attempts.front();
  const bool same_output = b.raw_status == c.raw_status && b.sqp_iterations == c.sqp_iterations &&
    b.residuals == c.residuals && b.statistics == c.statistics && b.evaluated_cost == c.evaluated_cost;
  std::cout << "B_C_initialization_bitwise_equal=true B_C_numerical_output_bitwise_equal="
            << (same_output ? "true" : "false") << '\n';

  apl::TerminalNmpcSolver shifted_solver;
  rebuild_prefix(shifted_solver, snapshot, directory, "D");
  const auto shifted = shifted_solver.diagnose_once(
    snapshot.request, apl::TerminalDiagnosticInitialization::kFreshShiftedPrimal);
  replay::write_result_json(directory / "D_fresh_shifted_primal.json", shifted);
  print_result("D_fresh_shifted_primal", shifted);
  require(shifted.attempts.size() == 1, "D must call target exactly once");
  require(shifted.attempts[0].initial.z == warm.attempts[0].initial.z &&
    shifted.attempts[0].initial.u == warm.attempts[0].initial.u,
    "A/D primal differs; not a single-factor internal-state comparison");
  std::cout << "A_D_primal_bitwise_equal=true\n";

  // Current production-of-offline-results policy, separate from diagnostic legacy paths.
  apl::TerminalNmpcSolver current_solver;
  rebuild_prefix(current_solver, snapshot, directory, "CURRENT");
  const auto current = current_solver.solve(snapshot.request);
  replay::write_result_json(directory / "CURRENT_policy.json", current);
  print_result("CURRENT_policy", current);
}
// 新旧candidate只记录逐字段差异，不把跨backend的数值差异伪装成输入变化。
void write_prefix_difference(
  const std::filesystem::path & path, const apl::TerminalNmpcCandidate & old_candidate,
  const apl::TerminalNmpcCandidate & new_candidate)
{
  require(!std::filesystem::exists(path), "refuse to overwrite prefix difference");
  std::ofstream stream(path);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream << std::setprecision(std::numeric_limits<double>::max_digits10);
  stream << "{\"schema\":\"terminal-cross-binding-candidate-difference-v1\","
         << "\"bitwise_equal\":" << (replay::encode_candidate(old_candidate) ==
    replay::encode_candidate(new_candidate) ? "true" : "false") << ",\"z_new_minus_old\":[";
  for (std::size_t k = 0; k <= 20; ++k) {
    if (k) {stream << ',';}
    std::array<double, 14> delta{};
    const Eigen::Matrix<double, 10, 1> dx = apl::TerminalNominalModel::pack_state(new_candidate.z[k].state) -
      apl::TerminalNominalModel::pack_state(old_candidate.z[k].state);
    const Eigen::Vector4d da = apl::TerminalNominalModel::pack_control(new_candidate.z[k].previous_control) -
      apl::TerminalNominalModel::pack_control(old_candidate.z[k].previous_control);
    for (int j = 0; j < 10; ++j) {delta[j] = dx(j);}
    for (int j = 0; j < 4; ++j) {delta[j + 10] = da(j);}
    json_numbers(stream, delta);
  }
  stream << "],\"u_new_minus_old\":[";
  for (std::size_t k = 0; k < 20; ++k) {
    if (k) {stream << ',';}
    const Eigen::Vector4d delta = apl::TerminalNominalModel::pack_control(new_candidate.u[k]) -
      apl::TerminalNominalModel::pack_control(old_candidate.u[k]);
    json_numbers(stream, delta);
  }
  stream << "],\"cost_new_minus_old\":" << new_candidate.total_cost - old_candidate.total_cost << "}\n";
}

void repaired_same_input_replay(
  const std::filesystem::path & snapshot_path, const std::filesystem::path & directory,
  bool hessian_comparison = false)
{
  const auto snapshot = replay::read_snapshot(snapshot_path);
  const auto original_bytes = replay::encode(snapshot);
  require(snapshot.prefix_requests.size() == snapshot.prefix_candidates.size() &&
    (hessian_comparison ? !snapshot.prefix_requests.empty() : snapshot.prefix_requests.size() == 2U),
    "fixed replay requires the original validated prefix snapshot");
  require(replay::encode(replay::decode(original_bytes)) == original_bytes, "lossless roundtrip failed");
  // 新RUN的身份副本，不改变旧文件/schema或将旧dual送入新backend。
  replay::write_snapshot(directory / "original_snapshot_roundtrip.bin", snapshot);
  replay::write_snapshot_json(directory / "original_snapshot.json", snapshot);
  const auto target_identity = replay::encode_request(snapshot.request);
  std::vector<std::pair<std::string, apl::TerminalSolveResult>> records;
  apl::TerminalNmpcSolver cold_solver;
  const auto fresh = cold_solver.diagnose_once(snapshot.request, apl::TerminalDiagnosticInitialization::kResetCold);
  replay::write_result_json(directory / "C_fresh_cold.json", fresh);
  print_result("C_fresh_cold", fresh);
  cold_solver.reset();
  const auto reset = cold_solver.diagnose_once(snapshot.request, apl::TerminalDiagnosticInitialization::kResetCold);
  replay::write_result_json(directory / "B_reset_cold.json", reset);
  print_result("B_reset_cold", reset);
  require(fresh.attempts.size() == 1U && reset.attempts.size() == 1U, "cold comparison must use one attempt each");
  const auto & c = fresh.attempts.front();
  const auto & b = reset.attempts.front();
  require(c.initial.lam[0].size() == 106U && (hessian_comparison ?
    (snapshot.initialization.lam[0].size() == 28U || snapshot.initialization.lam[0].size() == 106U) :
    snapshot.initialization.lam[0].size() == 28U), "unexpected current or input snapshot dual layout");
  require(replay::encode_initialization(c.initial) == replay::encode_initialization(b.initial),
    "same-binding fresh/reset initializations differ");
  require(c.raw_status == b.raw_status && c.sqp_iterations == b.sqp_iterations &&
    c.residuals == b.residuals && c.statistics == b.statistics && c.evaluated_cost == b.evaluated_cost &&
    replay::encode_initialization(c.final_iterate) == replay::encode_initialization(b.final_iterate),
    "same-binding fresh/reset numerical outputs differ");
  records.emplace_back("C_fresh_cold", fresh);
  records.emplace_back("B_reset_cold", reset);
  std::cout << "same_binding_cold_initial_and_final_bitwise_equal=true snapshot_lam0="
            << snapshot.initialization.lam[0].size() << " current_lam0=106\n";

  apl::TerminalNmpcSolver normal_solver;
  bool prefix_validated = true;
  for (std::size_t i = 0; i < snapshot.prefix_requests.size(); ++i) {
    const auto identity = replay::encode_request(snapshot.prefix_requests[i]);
    const auto result = normal_solver.solve(snapshot.prefix_requests[i]);
    const auto label = "CURRENT_prefix_" + std::to_string(i);
    replay::write_result_json(directory / (label + ".json"), result);
    print_result(label, result);
    require(replay::encode_request(snapshot.prefix_requests[i]) == identity, "original prefix request mutated");
    if (result.candidate) {
      const auto checked = apl::TerminalNmpcSolver::validate_candidate_evidence(
        snapshot.prefix_requests[i], *result.candidate, *result.raw_backend_status,
        result.kkt_residual_max, result.elapsed_s);
      replay::write_result_json(directory / (label + "_candidate_validation.json"), checked);
      require(checked.candidate.has_value(), "repaired prefix failed independent complete validator");
      write_prefix_difference(directory / (label + "_difference.json"), snapshot.prefix_candidates[i], *result.candidate);
    } else {
      prefix_validated = false;
      std::cout << label << " cross_version_candidate_difference=UNAVAILABLE_NO_VALIDATED_CANDIDATE\n";
    }
    records.emplace_back(label, result);
    if (!prefix_validated) {break;}
  }
  if (!prefix_validated) {
    // 原前缀失败不能伪造history或继续正常target；独立cold证据已经保存。
    std::ofstream marker(directory / "normal_policy_not_reached.json");
    marker << "{\"status\":\"NOT_REACHED\",\"reason\":\"prefix_has_no_validated_candidate\"}\n";
    for (const auto & record : records) {
      for (std::size_t a = 0; a < record.second.attempts.size(); ++a) {
        write_final_backend_evaluation(directory / (record.first + "_attempt_" + std::to_string(a) +
          "_final_backend.json"), record.second.attempts[a]);
      }
    }
    throw std::runtime_error("normal fixed target not reached: prefix failed; independent cold results retained");
  }
  // 保持历史target的previous_control；原eligibility自然决定warm或reset。
  const auto current = normal_solver.solve(snapshot.request);
  replay::write_result_json(directory / "CURRENT_policy.json", current);
  print_result("CURRENT_policy", current);
  std::cout << "normal_policy_warm_reason=" << current.warm_start_reason << '\n';
  require(replay::encode_request(snapshot.request) == target_identity && replay::encode(snapshot) == original_bytes,
    "original request/snapshot changed during repaired replay");
  records.emplace_back("CURRENT_policy", current);
  // 先保存全部真实结果，再做独立零次solve的末态导数求值。
  for (const auto & record : records) {
    for (std::size_t a = 0; a < record.second.attempts.size(); ++a) {
      write_final_backend_evaluation(directory / (record.first + "_attempt_" + std::to_string(a) +
        "_final_backend.json"), record.second.attempts[a]);
    }
  }
  require(prefix_validated, "original-prefix repaired qualification failed; results retained, no readiness promotion");
  std::cout << "REPAIRED_SAME_INPUT_CAPTURE_COMPLETE original_request_identity_unchanged=true "
            << "(fixed input sequence, NOT new closed-loop execution or convergence PASS)\n";
}
/** @brief 按原HEAVE相邻测试捕获输入，保存cold backend调用前初值；不搜索失败样本。 */
void capture_heave(
  const std::filesystem::path & snapshot_path, const std::filesystem::path & directory)
{
  require(!std::filesystem::exists(snapshot_path), "HEAVE snapshot already exists");
  const auto config = apl::TerminalNmpcClosedLoop::reference_scenario(apl::TerminalOfflineScenarioId::kHeave);
  const auto request0 = replay::make_request(config, config.initial_state, config.initial_previous_control, 0);
  apl::TerminalNmpcSolver warm_solver;
  const auto first = warm_solver.solve(request0);
  replay::write_result_json(directory / "HEAVE_prefix.json", first);
  print_result("HEAVE_prefix", first);
  require(first.candidate.has_value() && first.raw_backend_status == 0 && !first.attempts.empty(),
    "HEAVE original prefix did not validate; cannot freeze adjacent input");
  const auto checked = apl::TerminalNmpcSolver::validate_candidate_evidence(
    request0, *first.candidate, *first.raw_backend_status, first.kkt_residual_max, first.elapsed_s);
  replay::write_result_json(directory / "HEAVE_prefix_candidate_validation.json", checked);
  require(checked.candidate.has_value(), "HEAVE prefix independent validation failed");
  // 同一既有schema保存真实成功末态，供两个独立evaluation capsule作零次solve核验。
  replay::Snapshot sample;
  sample.request = request0;
  sample.prefix_requests.push_back(request0);
  sample.prefix_candidates.push_back(*first.candidate);
  sample.initialization = first.attempts.back().final_iterate;
  replay::write_snapshot(directory / "validated_prefix.bin", sample);
  replay::write_snapshot_json(directory / "validated_prefix.bin.json", sample);

  apl::TerminalNominalState next;
  std::string reason;
  require(apl::TerminalNominalModel::rk4_step(config.initial_state, first.candidate->u.front(),
    config.model, apl::TerminalNominalModel::kNominalDtS, &next, &reason), "HEAVE prefix plant failed: " + reason);
  replay::Snapshot snapshot;
  snapshot.request = replay::make_request(config, next, first.candidate->u.front(), 1);
  snapshot.prefix_requests.push_back(request0);
  snapshot.prefix_candidates.push_back(*first.candidate);
  const auto warm = warm_solver.solve(snapshot.request);
  replay::write_result_json(directory / "HEAVE_warm.json", warm);
  print_result("HEAVE_warm", warm);
  apl::TerminalNmpcSolver cold_solver;
  const auto cold = cold_solver.diagnose_once(snapshot.request, apl::TerminalDiagnosticInitialization::kResetCold,
    [&](const apl::TerminalBackendInitialization & initial) {
      require(initial.lam[0].size() == 106U, "HEAVE capture requires bound GN NH0=39");
      snapshot.initialization = initial;
      replay::write_snapshot(snapshot_path, snapshot);
      replay::write_snapshot_json(snapshot_path.string() + ".json", snapshot);
      require(replay::encode(replay::read_snapshot(snapshot_path)) == replay::encode(snapshot),
        "HEAVE snapshot lossless roundtrip failed");
      std::cout << "HEAVE_snapshot_saved_before_fresh_cold_backend=true\n";
    });
  replay::write_result_json(directory / "HEAVE_fresh_cold.json", cold);
  print_result("HEAVE_fresh_cold", cold);
  require(std::filesystem::exists(snapshot_path), "HEAVE snapshot not captured before backend");
  std::cout << "HEAVE_INPUT_CAPTURE_COMPLETE (actual result retained; not a success gate)\n";
}

/** @brief 已落盘primal/dual的独立函数/导数求值，不运行任何NLP/QP solve。 */
void evaluate_snapshot(
  const std::filesystem::path & snapshot_path, const std::filesystem::path & directory)
{
  const auto snapshot = replay::read_snapshot(snapshot_path);
  require(snapshot.initialization.lam[0].size() == 106U, "evaluation requires NH0=39 sample");
  replay::write_snapshot_json(directory / "source_sample.json", snapshot);
  apl::TerminalBackendAttempt attempt;
  attempt.raw_status = -1;  // 此进程没有solve；成功来源由独立保存的prefix/validator证据验证。
  attempt.initial = snapshot.initialization;
  attempt.final_iterate = snapshot.initialization;
  const auto x0 = apl::TerminalNominalModel::pack_state(snapshot.request.x0);
  const auto a0 = apl::TerminalNominalModel::pack_control(snapshot.request.previous_control);
  for (int j = 0; j < 10; ++j) {attempt.initial.z[0][j] = x0[j];}
  for (int j = 0; j < 4; ++j) {attempt.initial.z[0][j + 10] = a0[j];}
  write_final_backend_evaluation(directory / "evaluation.json", attempt);
  std::cout << "ZERO_SOLVE_HESSIAN_EVALUATION_COMPLETE solver_calls=0 iterate_updates=0\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 4 || (std::string(argv[1]) != "capture" && std::string(argv[1]) != "replay" &&
      std::string(argv[1]) != "stationarity" && std::string(argv[1]) != "repaired" &&
      std::string(argv[1]) != "qualified" && std::string(argv[1]) != "capture-heave" &&
      std::string(argv[1]) != "evaluate")) {
      std::cerr << "Usage: terminal_nmpc_replay {capture|replay|stationarity|repaired|qualified|capture-heave|evaluate} SNAPSHOT.bin NEW_OUTPUT_DIRECTORY\n";
      return 64;
    }
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    Dl_info library{};
    require(dladdr(reinterpret_cast<void *>(&terminal_landing_acados_solve), &library) != 0,
      "cannot establish actual loaded landing shared-library identity");
    std::cout << "loaded_landing_library=" << library.dli_fname << '\n';
    const std::filesystem::path snapshot_path(argv[2]);
    const std::filesystem::path directory(argv[3]);
    require(!std::filesystem::exists(directory), "output directory already exists; preserve evidence");
    std::filesystem::create_directories(directory);
    if (std::string(argv[1]) == "repaired" || std::string(argv[1]) == "qualified") {
      repaired_same_input_replay(snapshot_path, directory, std::string(argv[1]) == "qualified");
      return 0;
    }
    if (std::string(argv[1]) == "capture-heave") {
      capture_heave(snapshot_path, directory);
      return 0;
    }
    if (std::string(argv[1]) == "evaluate") {
      evaluate_snapshot(snapshot_path, directory);
      return 0;
    }
    // replay/stationarity保留原legacy逐位断言；不得用这些入口验收修复后的跨版本数值。
    apl::TerminalNmpcSolver solver;
    replay::Snapshot snapshot;
    if (std::string(argv[1]) == "stationarity") {
      snapshot = replay::read_snapshot(snapshot_path);
      require(replay::encode(replay::decode(replay::encode(snapshot))) == replay::encode(snapshot),
        "original snapshot roundtrip failed");
      require(snapshot.prefix_requests.size() == 2U && snapshot.prefix_candidates.size() == 2U,
        "stationarity comparison requires the original two validated prefix requests");
      std::vector<apl::TerminalSolveResult> results;
      // 正常 solve 策略，不使用 diagnostic 初始化分支。先完成并保存整段原始求解。
      for (std::size_t i = 0; i < snapshot.prefix_requests.size(); ++i) {
        const auto result = solver.solve(snapshot.prefix_requests[i]);
        replay::write_result_json(directory / ("CURRENT_prefix_" + std::to_string(i) + ".json"), result);
        print_result("CURRENT_prefix_" + std::to_string(i), result);
        require(result.semantic_status == apl::TerminalSolveStatus::kValidatedCandidate && result.candidate,
          "normal-policy original prefix failed");
        require(replay::encode_candidate(*result.candidate) == replay::encode_candidate(snapshot.prefix_candidates[i]),
          "normal-policy prefix differs bitwise from original snapshot");
        results.push_back(result);
      }
      const auto result = solver.solve(snapshot.request);
      replay::write_result_json(directory / "CURRENT_policy.json", result);
      print_result("CURRENT_policy", result);
      require(!result.attempts.empty(), "target did not reach backend");
      require(replay::encode_initialization(result.attempts.front().initial) ==
        replay::encode_initialization(snapshot.initialization), "normal-policy target initial state changed");
      std::cout << "prefix_candidates_and_target_initialization_match_snapshot_bitwise=true\n";
      // 全部原始结果保存后，在与 normal solver 无连接的零次 solve capsule 求值。
      for (std::size_t i = 0; i < results.size(); ++i) {
        for (std::size_t a = 0; a < results[i].attempts.size(); ++a) {
          write_final_backend_evaluation(directory / ("CURRENT_prefix_" + std::to_string(i) +
            "_attempt_" + std::to_string(a) + "_final_backend.json"), results[i].attempts[a]);
        }
      }
      for (std::size_t a = 0; a < result.attempts.size(); ++a) {
        write_final_backend_evaluation(directory / ("CURRENT_policy_attempt_" + std::to_string(a) +
          "_final_backend.json"), result.attempts[a]);
      }
      std::cout << "STATIONARITY_CAPTURE_COMPLETE (not convergence or readiness PASS)\n";
      return 0;
    }
    apl::TerminalSolveResult warm;
    if (std::string(argv[1]) == "capture") {
      require(!std::filesystem::exists(snapshot_path), "snapshot already exists");
      const auto config = apl::TerminalNmpcClosedLoop::reference_scenario(apl::TerminalOfflineScenarioId::kRollPitch);
      auto state = config.initial_state;
      auto previous = config.initial_previous_control;
      for (int cycle = 0; cycle < 2; ++cycle) {
        const auto request = replay::make_request(config, state, previous, cycle);
        const auto result = solver.solve(request);
        replay::write_result_json(directory / ("capture_prefix_" + std::to_string(cycle) + ".json"), result);
        print_result("capture_prefix_" + std::to_string(cycle), result);
        require(result.semantic_status == apl::TerminalSolveStatus::kValidatedCandidate && result.candidate,
          "fixed reference prefix failed before target request");
        snapshot.prefix_requests.push_back(request);
        snapshot.prefix_candidates.push_back(*result.candidate);
        const auto applied = result.candidate->u.front();
        apl::TerminalNominalState next;
        std::string reason;
        require(apl::TerminalNominalModel::rk4_step(state, applied, config.model,
          apl::TerminalNominalModel::kNominalDtS, &next, &reason), "prefix plant failure: " + reason);
        state = next; previous = applied;
      }
      snapshot.request = replay::make_request(config, state, previous, 2);
      warm = solver.diagnose_once(snapshot.request, apl::TerminalDiagnosticInitialization::kExistingWarm,
        [&](const apl::TerminalBackendInitialization & initial) {
          snapshot.initialization = initial;
          // This callback runs after initialization and before the third request's solve.
          replay::write_snapshot(snapshot_path, snapshot);
          replay::write_snapshot_json(snapshot_path.string() + ".json", snapshot);
          const auto loaded = replay::read_snapshot(snapshot_path);
          require(replay::encode(loaded) == replay::encode(snapshot), "lossless roundtrip failed");
          std::cout << "snapshot_saved_before_cycle_2_backend=true roundtrip_bitwise_equal=true\n";
        });
    } else {
      snapshot = replay::read_snapshot(snapshot_path);
      require(replay::encode(replay::decode(replay::encode(snapshot))) == replay::encode(snapshot),
        "snapshot roundtrip failed");
      rebuild_prefix(solver, snapshot, directory, "A");
      warm = solver.diagnose_once(snapshot.request, apl::TerminalDiagnosticInitialization::kExistingWarm,
        [&](const apl::TerminalBackendInitialization & initial) {
          require(replay::encode_initialization(initial) == replay::encode_initialization(snapshot.initialization),
            "A initialization differs from exact captured backend state");
          std::cout << "A_initialization_matches_snapshot_bitwise=true\n";
        });
    }
    require(std::filesystem::exists(snapshot_path), "target was rejected before snapshot capture");
    run_comparisons(solver, snapshot, warm, directory);
    std::cout << "DIAGNOSTIC_CAPTURE_COMPLETE (not a readiness assertion)\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "REPLAY_ERROR: " << error.what() << '\n';
    return 1;
  }
}
