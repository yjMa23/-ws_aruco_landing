// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <Eigen/Core>
#include <acados/ocp_nlp/ocp_nlp_constraints_bgh.h>
#include <acados/ocp_nlp/ocp_nlp_cost_nls.h>
#include <acados/ocp_nlp/ocp_nlp_dynamics_disc.h>
#include <acados/ocp_nlp/ocp_nlp_reg_project.h>
#include <acados/ocp_nlp/ocp_nlp_sqp.h>
#include <acados/ocp_qp/ocp_qp_hpipm.h>
#include <acados/ocp_qp/ocp_qp_partial_condensing.h>
#include <blasfeo_d_aux.h>
#include <hpipm_d_ocp_qp_red.h>
#include <hpipm_d_part_cond.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "acados_solver_terminal_landing.h"
#include "aruco_precision_landing_cpp/terminal_nmpc_solver.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
namespace shrinking_math
{
using Matrices = std::vector<std::vector<double>>;
using Bytes = std::vector<unsigned char>;
constexpr int kNx = 14;
constexpr int kNu = 4;

void append(Bytes & output, const void * data, std::size_t size)
{
  if (size == 0U) {return;}
  const auto * first = static_cast<const unsigned char *>(data);
  output.insert(output.end(), first, first + size);
}
void append(Bytes & output, const blasfeo_dmat & matrix)
{
  append(output, &matrix, sizeof(matrix));
  append(output, matrix.mem, static_cast<std::size_t>(matrix.memsize));
}
void append(Bytes & output, const blasfeo_dvec & vector)
{
  append(output, &vector, sizeof(vector));
  append(output, vector.mem, static_cast<std::size_t>(vector.memsize));
}

/** @brief 实际N的独立capsule；只创建/precompute/regularize/condense，禁止调用NLP/QP solve。 */
class Fixture
{
public:
  explicit Fixture(int intervals)
  : n(intervals), capsule_(create(intervals), &destroy)
  {
    config = terminal_landing_acados_get_nlp_config(capsule_.get());
    dims = terminal_landing_acados_get_nlp_dims(capsule_.get());
    solver = terminal_landing_acados_get_nlp_solver(capsule_.get());
    sqp_options = static_cast<ocp_nlp_sqp_opts *>(terminal_landing_acados_get_nlp_opts(capsule_.get()));
    options = sqp_options->nlp_opts;
    memory = static_cast<ocp_nlp_sqp_memory *>(solver->mem)->nlp_mem;
    qp = memory->qp_in;
    nlp_input = terminal_landing_acados_get_nlp_in(capsule_.get());
    plan = terminal_landing_acados_get_nlp_plan(capsule_.get());
    cond_dims = static_cast<ocp_qp_partial_condensing_dims *>(dims->qp_solver->xcond_dims);
    cond_options = static_cast<ocp_qp_partial_condensing_opts *>(options->qp_solver_opts->xcond_opts);
    ipm = static_cast<ocp_qp_hpipm_opts *>(options->qp_solver_opts->qp_solver_opts)->hpipm_opts;
    inspect_layout();
    // precompute绑定QP内存但不执行约束更新；复制实际BGH model的固定状态索引。
    d_ocp_qp_set_all_zero(qp);
    const auto * model = static_cast<ocp_nlp_constraints_bgh_model *>(nlp_input->constraints[0]);
    std::copy_n(model->idxb, kNx, qp->idxb[0]);
    std::copy_n(model->idxe, kNx, qp->idxe[0]);
    set_hessians(1.0, 1.0, true);
    for (int k = 0; k < n; ++k) {
      std::vector<double> a(kNx * kNx, 0.0), b(kNx * kNu, 0.0);
      for (int c = 0; c < 10; ++c) {
        for (int r = 0; r < 10; ++r) {
          a[static_cast<std::size_t>(r + kNx * c)] =
            (r == c ? 0.16 : 0.0) + 0.0001 * (1 + r + 2 * c + k);
        }
      }
      for (int c = 0; c < kNu; ++c) {
        for (int r = 0; r < 10; ++r) {
          b[static_cast<std::size_t>(r + kNx * c)] = 0.0007 * (1 + 2 * r + c + 3 * k);
        }
        b[static_cast<std::size_t>(10 + c + kNx * c)] = 1.0;
      }
      set_dynamics(k, a, b);
    }
  }

  void inspect_layout() const
  {
    if (n < 1 || n > 20 || plan->N != n || dims->N != n || qp->dim->N != n ||
      dims->regularize->N != n || plan->regularization != PROJECT ||
      plan->nlp_solver != SQP || plan->ocp_qp_solver_plan.qp_solver != PARTIAL_CONDENSING_HPIPM ||
      cond_options->N2 != std::min(n, 5) || cond_options->ric_alg != 0 || ipm->square_root_alg != 0 ||
      sqp_options->tol_stat != 1e-8 || sqp_options->tol_eq != 1e-8 ||
      sqp_options->tol_ineq != 1e-8 || sqp_options->tol_comp != 1e-8 ||
      sqp_options->max_iter != 100 || ipm->iter_max != 100 ||
      options->levenberg_marquardt != 1e-6 || options->fixed_hess != 0 ||
      static_cast<ocp_nlp_reg_project_opts *>(options->regularize)->epsilon != 1e-4)
    {
      throw std::runtime_error("actual shrinking capsule options/grid differ from frozen contract");
    }
    const auto * reg = static_cast<ocp_nlp_reg_project_memory *>(memory->regularize_mem);
    for (int k = 0; k <= n; ++k) {
      const int nu = k < n ? kNu : 0;
      const auto * c = static_cast<ocp_nlp_constraints_bgh_opts *>(options->constraints[k]);
      const auto * cost = static_cast<ocp_nlp_cost_nls_opts *>(options->cost[k]);
      if (dims->nx[k] != kNx || dims->nu[k] != nu || dims->ns[k] != 0 || dims->nz[k] != 0 ||
        qp->dim->nx[k] != kNx || qp->dim->nu[k] != nu || qp->dim->ns[k] != 0 ||
        qp->dim->nbxe[k] != (k == 0 ? kNx : 0) || qp->dim->nbue[k] != 0 || qp->dim->nge[k] != 0 ||
        qp->dim->nbx[k] != (k == 0 ? kNx : 0) || qp->dim->nbu[k] != 0 ||
        qp->dim->ng[k] != (k < n ? 39 : 42) || dims->regularize->nx[k] != kNx ||
        dims->regularize->nu[k] != nu || reg->RSQrq[k] != &qp->RSQrq[k] ||
        cost->gauss_newton_hess || c->compute_hess != 1 || plan->nlp_cost[k] != NONLINEAR_LS)
      {
        throw std::runtime_error("actual shrinking stage/pointer/EXACT layout differs from frozen contract");
      }
      if (k < n) {
        double ts = 0.0;
        ocp_nlp_in_get(config, dims, nlp_input, k, "Ts", &ts);
        const auto * dyn = static_cast<ocp_nlp_dynamics_disc_opts *>(options->dynamics[k]);
        const auto * model = static_cast<ocp_nlp_cost_nls_model *>(nlp_input->cost[k]);
        if (ts != .05 || model->scaling != .05 || dyn->compute_hess != 1 ||
          plan->nlp_dynamics[k] != DISCRETE_MODEL)
        {
          throw std::runtime_error("shrinking capsule must retain compiled discrete .05 dynamics/scaling");
        }
      }
    }
    for (int b = 0; b <= cond_options->N2; ++b) {
      const int size = b == cond_options->N2 ? 0 : n / cond_options->N2 + (b < n % cond_options->N2 ? 1 : 0);
      const auto & arg = cond_options->hpipm_pcond_opts->cond_arg[b];
      if (cond_dims->block_size[b] != size || arg.square_root_alg != 0 ||
        arg.cond_last_stage != (b == cond_options->N2 ? 1 : 0))
      {
        throw std::runtime_error("actual partial-condensing block/ric0 layout mismatch");
      }
    }
  }

  void set_hessians(double r_diagonal, double q_diagonal, bool dense = false)
  {
    for (int k = 0; k <= n; ++k) {
      const int nu = k < n ? kNu : 0, nv = nu + kNx;
      std::vector<double> raw(static_cast<std::size_t>((nv + 1) * nv), 0.0);
      for (int c = 0; c < nv; ++c) {
        for (int r = c; r < nv; ++r) {
          raw[static_cast<std::size_t>(r + (nv + 1) * c)] =
            (r == c ? (r < nu ? r_diagonal : q_diagonal) : 0.0) +
            (dense ? .00001 * (1 + r + k) * (1 + c + k) : 0.0);
        }
        for (int r = 0; r < c; ++r) {
          raw[static_cast<std::size_t>(r + (nv + 1) * c)] = .71 + .001 * (k + 2 * r + 3 * c);
        }
        raw[static_cast<std::size_t>(nv + (nv + 1) * c)] = -.23 - .003 * (k + c);
      }
      std::memset(qp->RSQrq[k].mem, 0, static_cast<std::size_t>(qp->RSQrq[k].memsize));
      blasfeo_pack_dmat(nv + 1, nv, raw.data(), nv + 1, &qp->RSQrq[k], 0, 0);
    }
  }

  void set_dynamics(int k, const std::vector<double> & a, const std::vector<double> & b)
  {
    d_ocp_qp_set_A(k, const_cast<double *>(a.data()), qp);
    d_ocp_qp_set_B(k, const_cast<double *>(b.data()), qp);
  }

  Matrices hessians() const
  {
    Matrices result;
    for (int k = 0; k <= n; ++k) {
      const int nv = kNx + (k < n ? kNu : 0);
      std::vector<double> h(static_cast<std::size_t>(nv * nv));
      blasfeo_unpack_dmat(nv, nv, &qp->RSQrq[k], 0, 0, h.data(), nv);
      for (int c = 0; c < nv; ++c) {
        for (int r = 0; r < c; ++r) {h[static_cast<std::size_t>(r + nv * c)] = h[static_cast<std::size_t>(c + nv * r)];}
      }
      result.push_back(std::move(h));
    }
    return result;
  }
  Matrices dynamics(bool state) const
  {
    Matrices result;
    for (int k = 0; k < n; ++k) {
      std::vector<double> a(static_cast<std::size_t>(kNx * (state ? kNx : kNu)));
      if (state) {d_ocp_qp_get_A(k, qp, a.data());} else {d_ocp_qp_get_B(k, qp, a.data());}
      result.push_back(std::move(a));
    }
    return result;
  }
  Bytes hessian_bytes() const
  {
    Bytes result;
    for (int k = 0; k <= n; ++k) {append(result, qp->RSQrq[k]);}
    return result;
  }
  Bytes other_bytes() const
  {
    Bytes result;
    for (int k = 0; k <= n; ++k) {
      append(result, qp->DCt[k]);
      for (auto * v : {&qp->rqz[k], &qp->d[k], &qp->d_mask[k], &qp->m[k], &qp->Z[k]}) {append(result, *v);}
      append(result, qp->idxb[k], static_cast<std::size_t>(qp->dim->nb[k]) * sizeof(int));
      append(result, qp->idxs_rev[k], static_cast<std::size_t>(qp->dim->nb[k] + qp->dim->ng[k]) * sizeof(int));
      append(result, qp->idxe[k], static_cast<std::size_t>(qp->dim->nbue[k] + qp->dim->nbxe[k] + qp->dim->nge[k]) * sizeof(int));
      append(result, &qp->diag_H_flag[k], sizeof(int));
      const int nv = kNx + (k < n ? kNu : 0);
      std::vector<double> gradient(static_cast<std::size_t>(nv));
      blasfeo_unpack_dmat(1, nv, &qp->RSQrq[k], nv, 0, gradient.data(), 1);
      append(result, gradient.data(), gradient.size() * sizeof(double));
      for (auto * v : {&memory->qp_out->ux[k], &memory->qp_out->lam[k], &memory->qp_out->t[k]}) {append(result, *v);}
      if (k < n) {append(result, qp->BAbt[k]); append(result, qp->b[k]); append(result, memory->qp_out->pi[k]);}
    }
    return result;
  }
  void callback(bool lhs)
  {
    const auto function = lhs ? config->regularize->regularize_lhs : config->regularize->regularize;
    function(config->regularize, dims->regularize, options->regularize, memory->regularize_mem);
  }

  int n;
  ocp_nlp_config * config;
  ocp_nlp_dims * dims;
  ocp_nlp_solver * solver;
  ocp_nlp_sqp_opts * sqp_options;
  ocp_nlp_opts * options;
  ocp_nlp_memory * memory;
  ocp_qp_in * qp;
  ocp_nlp_in * nlp_input;
  ocp_nlp_plan_t * plan;
  ocp_qp_partial_condensing_dims * cond_dims;
  ocp_qp_partial_condensing_opts * cond_options;
  d_ocp_qp_ipm_arg * ipm;

private:
  static terminal_landing_solver_capsule * create(int n)
  {
    if (n < 1 || n > 20) {throw std::runtime_error("unqualified interval count");}
    auto * capsule = terminal_landing_acados_create_capsule();
    if (!capsule) {throw std::runtime_error("shrinking fixture allocation failed");}
    std::vector<double> dt(static_cast<std::size_t>(n), .05);
    if (terminal_landing_acados_create_with_discretization(capsule, n, dt.data()) != 0) {
      terminal_landing_acados_free_capsule(capsule);
      throw std::runtime_error("shrinking fixture create/precompute failed");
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

/** @brief 自有HPIPM降维/凝聚workspace；仅调用代数接口，从真实QP读取实际矩阵。 */
struct Arena
{
  ~Arena() {for (void * p : allocations) {std::free(p);}}
  void * allocate(std::size_t n)
  {
    void * p = std::calloc(n ? n : 1, 1);
    if (!p) {throw std::bad_alloc();}
    allocations.push_back(p); return p;
  }
  std::vector<void *> allocations;
};

void numbers(std::ostream & out, const std::vector<double> & values)
{
  out << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {if (i) {out << ',';} out << values[i];}
  out << ']';
}
void integers(std::ostream & out, const int * values, int length)
{
  out << '[';
  for (int i = 0; i < length; ++i) {if (i) {out << ',';} out << values[i];}
  out << ']';
}
void matrices(std::ostream & out, const Matrices & values)
{
  out << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {if (i) {out << ',';} numbers(out, values[i]);}
  out << ']';
}
std::string condense(Fixture & fixture)
{
  Arena arena;
  const int n = fixture.n, nc = fixture.cond_options->N2;
  d_ocp_qp_dim rd, cd;
  d_ocp_qp_dim_create(n, &rd, arena.allocate(d_ocp_qp_dim_memsize(n)));
  d_ocp_qp_dim_create(nc, &cd, arena.allocate(d_ocp_qp_dim_memsize(nc)));
  d_ocp_qp_dim_reduce_eq_dof(fixture.qp->dim, &rd);
  d_ocp_qp rq;
  d_ocp_qp_create(&rd, &rq, arena.allocate(d_ocp_qp_memsize(&rd)));
  d_ocp_qp_reduce_eq_dof_arg ra;
  d_ocp_qp_reduce_eq_dof_arg_create(&ra, arena.allocate(d_ocp_qp_reduce_eq_dof_arg_memsize()));
  d_ocp_qp_reduce_eq_dof_arg_set_default(&ra);
  int alias = 0;
  d_ocp_qp_reduce_eq_dof_arg_set_alias_unchanged(&alias, &ra);
  d_ocp_qp_reduce_eq_dof_ws rw;
  d_ocp_qp_reduce_eq_dof_ws_create(fixture.qp->dim, &rw, arena.allocate(d_ocp_qp_reduce_eq_dof_ws_memsize(fixture.qp->dim)));
  d_ocp_qp_reduce_eq_dof(fixture.qp, &rq, &ra, &rw);
  std::vector<int> bs(static_cast<std::size_t>(nc + 1));
  d_part_cond_qp_compute_block_size(n, nc, bs.data());
  d_part_cond_qp_compute_dim(&rd, bs.data(), &cd);
  d_ocp_qp cq;
  d_ocp_qp_create(&cd, &cq, arena.allocate(d_ocp_qp_memsize(&cd)));
  d_part_cond_qp_arg ca;
  d_part_cond_qp_arg_create(nc, &ca, arena.allocate(d_part_cond_qp_arg_memsize(nc)));
  d_part_cond_qp_arg_set_default(&ca);
  d_part_cond_qp_arg_set_ric_alg(fixture.cond_options->ric_alg, &ca);
  d_part_cond_qp_ws cw;
  d_part_cond_qp_ws_create(&rd, bs.data(), &cd, &ca, &cw,
    arena.allocate(d_part_cond_qp_ws_memsize(&rd, bs.data(), &cd, &ca)));
  d_part_cond_qp_cond(&rq, &cq, &ca, &cw);
  Matrices h, a, b;
  for (int k = 0; k <= nc; ++k) {
    const int nv = cd.nu[k] + cd.nx[k];
    std::vector<double> block(static_cast<std::size_t>(nv * nv));
    blasfeo_unpack_dmat(nv, nv, &cq.RSQrq[k], 0, 0, block.data(), nv);
    for (int c = 0; c < nv; ++c) {
      for (int r = 0; r < c; ++r) {block[static_cast<std::size_t>(r + nv * c)] = block[static_cast<std::size_t>(c + nv * r)];}
    }
    h.push_back(std::move(block));
    if (k < nc) {
      std::vector<double> av(static_cast<std::size_t>(cd.nx[k + 1] * cd.nx[k]));
      std::vector<double> bv(static_cast<std::size_t>(cd.nx[k + 1] * cd.nu[k]));
      d_ocp_qp_get_A(k, &cq, av.data()); d_ocp_qp_get_B(k, &cq, bv.data());
      a.push_back(std::move(av)); b.push_back(std::move(bv));
    }
  }
  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10)
      << "{\"N2\":" << nc << ",\"ric_alg\":0,\"reduced_initial_nx\":" << rd.nx[0] << ",\"block_sizes\":";
  integers(out, bs.data(), nc + 1);
  out << ",\"nx\":"; integers(out, cd.nx, nc + 1);
  out << ",\"nu\":"; integers(out, cd.nu, nc + 1);
  out << ",\"ng\":"; integers(out, cd.ng, nc + 1);
  out << ",\"hessian\":"; matrices(out, h);
  out << ",\"dynamics_a\":"; matrices(out, a);
  out << ",\"dynamics_b\":"; matrices(out, b);
  out << ",\"cond_last_stage\":[";
  for (int k = 0; k <= nc; ++k) {if (k) {out << ',';} out << ca.cond_arg[k].cond_last_stage;}
  out << "],\"square_root_alg\":[";
  for (int k = 0; k <= nc; ++k) {if (k) {out << ',';} out << ca.cond_arg[k].square_root_alg;}
  out << "]}";
  return out.str();
}

void exclusive(const std::string & name, const std::string & value)
{
  const auto dir = std::filesystem::current_path() / "shrinking_math_cases";
  std::filesystem::create_directories(dir);
  const auto path = dir / (name + ".json");
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
  if (fd < 0) {throw std::runtime_error("exclusive shrinking evidence create failed: " + path.string());}
  std::size_t offset = 0;
  while (offset < value.size()) {
    const auto count = ::write(fd, value.data() + offset, value.size() - offset);
    if (count < 0 && errno == EINTR) {continue;}
    if (count <= 0) {::close(fd); throw std::runtime_error("shrinking evidence write failed");}
    offset += static_cast<std::size_t>(count);
  }
  if (::close(fd) != 0) {throw std::runtime_error("shrinking evidence close failed");}
}

void run_case(const std::string & name, Fixture & fixture, bool projected, bool lhs = false)
{
  TerminalQpCurvatureGuard guard(fixture.config, fixture.solver);
  ASSERT_TRUE(guard.enabled()); ASSERT_TRUE(guard.bindings_verified());
  guard.begin_attempt();
  const auto raw = fixture.hessian_bytes(), other = fixture.other_bytes();
  const auto before = fixture.hessians(), a = fixture.dynamics(true), b = fixture.dynamics(false);
  const auto condensed_before = condense(fixture);
  const bool cond_unchanged = raw == fixture.hessian_bytes() && other == fixture.other_bytes();
  EXPECT_TRUE(cond_unchanged);
  EXPECT_NO_THROW(fixture.callback(lhs));
  ASSERT_EQ(guard.events().size(), 1U); EXPECT_FALSE(guard.failed());
  const auto & event = guard.events().front();
  EXPECT_TRUE(event.valid); EXPECT_EQ(event.projected, projected); EXPECT_EQ(event.active_steps, fixture.n);
  EXPECT_EQ(event.reduced_before.size(), static_cast<std::size_t>(16 * fixture.n * fixture.n));
  EXPECT_EQ(raw == fixture.hessian_bytes(), !projected);
  EXPECT_EQ(other, fixture.other_bytes());
  const auto after = fixture.hessians();
  const auto after_raw = fixture.hessian_bytes(), after_other = fixture.other_bytes();
  const auto condensed_after = condense(fixture);
  EXPECT_EQ(after_raw, fixture.hessian_bytes()); EXPECT_EQ(after_other, fixture.other_bytes());
  if (!projected) {EXPECT_EQ(before, after); EXPECT_EQ(event.reduced_before, event.reduced_after);}
  if (projected) {EXPECT_GT(event.post_minimum_eigenvalue, 0.0);}
  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10)
      << "{\"schema\":\"terminal-shrinking-real-qp-math-v1\",\"name\":" << std::quoted(name)
      << ",\"N\":" << fixture.n << ",\"M\":" << 4 * fixture.n
      << ",\"NLP_solves\":0,\"QP_solves\":0,\"matrix_order\":\"column_major\",\"epsilon\":0.0001"
      << ",\"layout_verified\":true,\"bindings_verified\":" << (guard.bindings_verified() ? "true" : "false")
      << ",\"failed\":" << (guard.failed() ? "true" : "false")
      << ",\"raw_rsq_rq_unchanged\":" << (raw == fixture.hessian_bytes() ? "true" : "false")
      << ",\"non_hessian_data_unchanged\":" << (other == fixture.other_bytes() ? "true" : "false")
      << ",\"condensing_source_unchanged\":" << (cond_unchanged && after_raw == fixture.hessian_bytes() && after_other == fixture.other_bytes() ? "true" : "false")
      << ",\"initial_idxb\":"; integers(out, fixture.qp->idxb[0], kNx);
  out << ",\"initial_idxe\":"; integers(out, fixture.qp->idxe[0], kNx);
  out << ",\"nx\":"; integers(out, fixture.qp->dim->nx, fixture.n + 1);
  out << ",\"nu\":"; integers(out, fixture.qp->dim->nu, fixture.n + 1);
  out << ",\"nbxe\":"; integers(out, fixture.qp->dim->nbxe, fixture.n + 1);
  out << ",\"nbue\":"; integers(out, fixture.qp->dim->nbue, fixture.n + 1);
  out << ",\"nge\":"; integers(out, fixture.qp->dim->nge, fixture.n + 1);
  out << ",\"ng\":"; integers(out, fixture.qp->dim->ng, fixture.n + 1);
  out << ",\"time_steps\":[";
  for (int k = 0; k < fixture.n; ++k) {
    if (k) {out << ',';} double ts = 0.0;
    ocp_nlp_in_get(fixture.config, fixture.dims, fixture.nlp_input, k, "Ts", &ts); out << ts;
  }
  out << "],\"effective_options\":{\"cond_N\":" << fixture.cond_options->N2
      << ",\"cond_ric_alg\":" << fixture.cond_options->ric_alg
      << ",\"qp_ric_alg\":" << fixture.ipm->square_root_alg
      << ",\"tol_stat\":" << fixture.sqp_options->tol_stat << ",\"tol_eq\":" << fixture.sqp_options->tol_eq
      << ",\"tol_ineq\":" << fixture.sqp_options->tol_ineq << ",\"tol_comp\":" << fixture.sqp_options->tol_comp
      << ",\"max_iter\":" << fixture.sqp_options->max_iter << ",\"qp_iter_max\":" << fixture.ipm->iter_max
      << ",\"levenberg_marquardt\":" << fixture.options->levenberg_marquardt
      << ",\"fixed_hess\":" << fixture.options->fixed_hess << ",\"exact_stage_options_verified\":true}"
      << ",\"hessian_before\":"; matrices(out, before);
  out << ",\"hessian_after\":"; matrices(out, after);
  out << ",\"dynamics_a\":"; matrices(out, a);
  out << ",\"dynamics_b\":"; matrices(out, b);
  out << ",\"event\":{\"active_steps\":" << event.active_steps << ",\"valid\":" << (event.valid ? "true" : "false")
      << ",\"projected\":" << (event.projected ? "true" : "false")
      << ",\"minimum_eigenvalue\":" << event.minimum_eigenvalue << ",\"reduced_inf_norm\":" << event.reduced_inf_norm
      << ",\"rho\":" << event.rho << ",\"post_minimum_eigenvalue\":" << event.post_minimum_eigenvalue
      << ",\"failure_reason\":" << std::quoted(event.failure_reason) << ",\"hessian_before\":";
  matrices(out, event.hessian_before); out << ",\"hessian_after\":"; matrices(out, event.hessian_after);
  out << ",\"dynamics_a\":"; matrices(out, event.dynamics_a);
  out << ",\"dynamics_b\":"; matrices(out, event.dynamics_b);
  out << ",\"reduced_before\":"; numbers(out, event.reduced_before);
  out << ",\"reduced_after\":"; numbers(out, event.reduced_after);
  out << "},\"condensed_before\":" << condensed_before << ",\"condensed_after\":" << condensed_after << "}\n";
  exclusive("N" + std::to_string(fixture.n) + "_" + name, out.str());
}
}  // namespace shrinking_math

TEST(TerminalShrinkingHorizonMath, EveryActualHorizonHasQualifiedLayoutGuardProjectAndRic0Condensing)
{
  namespace math = shrinking_math;
  for (int n = 1; n <= 20; ++n) {
    SCOPED_TRACE(n);
    for (const std::string name : {"positive_dense", "positive_lhs", "positive_reduced_indefinite", "negative", "zero",
        "threshold_below", "threshold_equal", "threshold_above"})
    {
      SCOPED_TRACE(name);
      math::Fixture fixture(n);
      bool project = name == "negative" || name == "zero" || name == "threshold_below" || name == "threshold_equal";
      if (name == "negative") {fixture.set_hessians(-.75, -.75, true);}
      if (name == "zero") {fixture.set_hessians(0.0, 0.0);}
      if (name == "positive_reduced_indefinite" || name.find("threshold_") == 0U) {
        double lambda = 1.0;
        if (name.find("threshold_") == 0U) {
          lambda = 64.0 * std::numeric_limits<double>::epsilon() * (4 * n);
          if (name == "threshold_below") {lambda = std::nextafter(lambda, 0.0);}
          if (name == "threshold_above") {lambda = std::nextafter(lambda, std::numeric_limits<double>::infinity());}
        }
        fixture.set_hessians(lambda, -2.0);
        for (int k = 0; k < n; ++k) {
          std::vector<double> a(14 * 14, 0.0), b(14 * 4, 0.0);
          for (int j = 0; j < 14; ++j) {a[static_cast<std::size_t>(j + 14 * j)] = 1.0;}
          fixture.set_dynamics(k, a, b);
        }
      }
      math::run_case(name, fixture, project, name == "positive_lhs" || name == "zero");
    }
  }
}

TEST(TerminalShrinkingHorizonMath, OneIntervalHasAnalyticReducedHessianAndNoInitialStateContribution)
{
  namespace math = shrinking_math;
  for (const bool change : {false, true}) {
    math::Fixture fixture(1);
    if (change) {
      auto a = fixture.dynamics(true).front(), b = fixture.dynamics(false).front();
      std::fill(a.begin(), a.end(), 1.0e250); fixture.set_dynamics(0, a, b);
      // 非零且巨大的A0/S0不进入固定delta_z0=0的N1曲率；有限输入不会触发tangent overflow。
      std::vector<double> s(4 * 14, -1.0e120);
      d_ocp_qp_set_S(0, s.data(), fixture.qp);
    }
    math::run_case(change ? "n1_analytic_changed_a_s" : "n1_analytic", fixture, false);
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

namespace aruco_precision_landing_cpp
{
namespace
{
namespace shrinking_math
{
/** @brief 只改已分配字段的离线故障；任何断言返回/异常都先恢复native布局再析构capsule。 */
template<typename T>
class RestoreField
{
public:
  RestoreField(T & field, T fault) : field_(field), original_(field) {field_ = fault;}
  ~RestoreField() noexcept {field_ = original_;}
  RestoreField(const RestoreField &) = delete;
  RestoreField & operator=(const RestoreField &) = delete;
private:
  T & field_;
  T original_;
};

/** @brief 保存现有H/A/B分配的原始字节；有限overflow构造不改变指针或分配尺寸。 */
class RestoreNumerics
{
public:
  explicit RestoreNumerics(Fixture & fixture)
  {
    for (int k = 0; k <= fixture.n; ++k) {save(fixture.qp->RSQrq[k]);}
    for (int k = 0; k < fixture.n; ++k) {save(fixture.qp->BAbt[k]);}
  }
  ~RestoreNumerics() noexcept
  {
    for (const auto & saved : data_) {std::memcpy(saved.first, saved.second.data(), saved.second.size());}
  }
private:
  void save(const blasfeo_dmat & matrix)
  {
    Bytes bytes;
    append(bytes, matrix.mem, static_cast<std::size_t>(matrix.memsize));
    data_.emplace_back(matrix.mem, std::move(bytes));
  }
  std::vector<std::pair<void *, Bytes>> data_;
};

/** @brief 使用创建时的固定容量取证，不能让故障nbxe/nbue/nge变成越界读的长度。 */
Bytes fault_other_bytes(const Fixture & fixture)
{
  Bytes result;
  append(result, fixture.qp, sizeof(*fixture.qp));
  append(result, fixture.qp->dim, sizeof(*fixture.qp->dim));
  const auto * d = fixture.qp->dim;
  for (const auto * values : {d->nx, d->nu, d->nb, d->nbx, d->nbu, d->ng, d->ns,
      d->nsbx, d->nsbu, d->nsg, d->nbxe, d->nbue, d->nge})
  {
    append(result, values, static_cast<std::size_t>(fixture.n + 1) * sizeof(int));
  }
  append(result, fixture.dims->regularize, sizeof(*fixture.dims->regularize));
  const auto * rd = fixture.dims->regularize;
  for (const auto * values : {rd->nx, rd->nu, rd->nbu, rd->nbx, rd->ng}) {
    append(result, values, static_cast<std::size_t>(fixture.n + 1) * sizeof(int));
  }
  append(result, &fixture.config->regularize, sizeof(fixture.config->regularize));
  append(result, fixture.config->regularize, sizeof(*fixture.config->regularize));
  append(result, fixture.options->regularize, sizeof(ocp_nlp_reg_project_opts));
  const auto * reg = static_cast<ocp_nlp_reg_project_memory *>(fixture.memory->regularize_mem);
  append(result, reg, sizeof(*reg));
  append(result, reg->RSQrq, static_cast<std::size_t>(fixture.n + 1) * sizeof(blasfeo_dmat *));
  // 每个N仍有u4/z14的stage0，native PROJECT工作区最大块为18；只读，不调用native PROJECT。
  append(result, reg->reg_hess, 18U * 18U * sizeof(double));
  append(result, reg->V, 18U * 18U * sizeof(double));
  append(result, reg->d, 18U * sizeof(double));
  append(result, reg->e, 18U * sizeof(double));
  append(result, fixture.memory->qp_out, sizeof(*fixture.memory->qp_out));
  for (int k = 0; k <= fixture.n; ++k) {
    append(result, fixture.qp->DCt[k]);
    for (auto * v : {&fixture.qp->rqz[k], &fixture.qp->d[k], &fixture.qp->d_mask[k],
        &fixture.qp->m[k], &fixture.qp->Z[k]}) {append(result, *v);}
    const int nb = k == 0 ? kNx : 0;
    const int ng = k < fixture.n ? 39 : 42;
    append(result, fixture.qp->idxb[k], static_cast<std::size_t>(nb) * sizeof(int));
    append(result, fixture.qp->idxs_rev[k], static_cast<std::size_t>(nb + ng) * sizeof(int));
    append(result, fixture.qp->idxe[k], static_cast<std::size_t>(nb) * sizeof(int));
    append(result, &fixture.qp->diag_H_flag[k], sizeof(int));
    for (auto * v : {&fixture.memory->qp_out->ux[k], &fixture.memory->qp_out->lam[k],
        &fixture.memory->qp_out->t[k]}) {append(result, *v);}
    if (k < fixture.n) {
      append(result, fixture.qp->BAbt[k]);
      append(result, fixture.qp->b[k]);
      append(result, fixture.memory->qp_out->pi[k]);
    }
  }
  return result;
}

void fault_number(std::ostream & out, double value)
{
  if (std::isfinite(value)) {out << value;}
  else if (std::isnan(value)) {out << "\"NaN\"";}
  else {out << (value > 0.0 ? "\"Infinity\"" : "\"-Infinity\"");}
}
void fault_numbers(std::ostream & out, const std::vector<double> & values)
{
  out << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {if (i) {out << ',';} fault_number(out, values[i]);}
  out << ']';
}
void fault_matrices(std::ostream & out, const Matrices & values)
{
  out << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {if (i) {out << ',';} fault_numbers(out, values[i]);}
  out << ']';
}

void exclusive_fault(const std::string & name, const std::string & value)
{
  // 与原162数学fixture分目录；其独立reference的exact file set保持不变。
  const auto dir = std::filesystem::current_path() / "shrinking_fault_cases";
  std::filesystem::create_directories(dir);
  const auto path = dir / (name + ".json");
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
  if (fd < 0) {throw std::runtime_error("exclusive shrinking fault create failed: " + path.string());}
  std::size_t offset = 0;
  while (offset < value.size()) {
    const auto count = ::write(fd, value.data() + offset, value.size() - offset);
    if (count < 0 && errno == EINTR) {continue;}
    if (count <= 0) {::close(fd); throw std::runtime_error("shrinking fault write failed");}
    offset += static_cast<std::size_t>(count);
  }
  if (::close(fd) != 0) {throw std::runtime_error("shrinking fault close failed");}
}

void failed_case(const std::string & name, Fixture & fixture,
  const std::string & expected_reason, bool lhs = false, bool inject = false)
{
  TerminalQpCurvatureGuard guard(fixture.config, fixture.solver);
  ASSERT_TRUE(guard.enabled()); ASSERT_TRUE(guard.bindings_verified());
  guard.begin_attempt(inject);
  const auto raw = fixture.hessian_bytes(), other = fault_other_bytes(fixture);
  const auto h = fixture.hessians(), a = fixture.dynamics(true), b = fixture.dynamics(false);
  bool callback_returned = false;
  EXPECT_NO_THROW(fixture.callback(lhs); callback_returned = true);
  EXPECT_TRUE(callback_returned);
  EXPECT_TRUE(guard.failed());
  EXPECT_EQ(raw, fixture.hessian_bytes()); EXPECT_EQ(other, fault_other_bytes(fixture));
  ASSERT_EQ(guard.events().size(), 1U);
  const auto & event = guard.events().front();
  EXPECT_FALSE(event.valid); EXPECT_FALSE(event.projected);
  EXPECT_EQ(event.active_steps, fixture.n);
  EXPECT_NE(event.failure_reason.find(expected_reason), std::string::npos) << event.failure_reason;
  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10)
      << "{\"schema\":\"terminal-shrinking-real-qp-fault-v1\",\"name\":" << std::quoted(name)
      << ",\"N\":" << fixture.n << ",\"M\":" << 4 * fixture.n
      << ",\"NLP_solves\":0,\"QP_solves\":0,\"callback\":" << std::quoted(lhs ? "regularize_lhs" : "regularize")
      << ",\"callback_returned\":" << (callback_returned ? "true" : "false")
      << ",\"bindings_verified\":" << (guard.bindings_verified() ? "true" : "false")
      << ",\"failed\":" << (guard.failed() ? "true" : "false")
      << ",\"raw_rsq_rq_unchanged\":" << (raw == fixture.hessian_bytes() ? "true" : "false")
      << ",\"all_other_qp_layout_native_workspace_and_dual_bytes_unchanged\":"
      << (other == fault_other_bytes(fixture) ? "true" : "false")
      << ",\"matrix_order\":\"column_major\",\"floating_encoding\":\"finite_numbers_or_NaN_Infinity_string_tokens\""
      << ",\"expected_failure_substring\":" << std::quoted(expected_reason)
      << ",\"initial_idxb\":"; integers(out, fixture.qp->idxb[0], kNx);
  out << ",\"initial_idxe\":"; integers(out, fixture.qp->idxe[0], kNx);
  out << ",\"nbxe\":"; integers(out, fixture.qp->dim->nbxe, fixture.n + 1);
  out << ",\"nbue\":"; integers(out, fixture.qp->dim->nbue, fixture.n + 1);
  out << ",\"nge\":"; integers(out, fixture.qp->dim->nge, fixture.n + 1);
  const auto * reg = static_cast<ocp_nlp_reg_project_memory *>(fixture.memory->regularize_mem);
  out << ",\"project_memory_bindings\":[";
  for (int k = 0; k <= fixture.n; ++k) {
    if (k) {out << ',';} out << (reg->RSQrq[k] == &fixture.qp->RSQrq[k] ? "true" : "false");
  }
  out << "],\"epsilon\":";
  fault_number(out, static_cast<ocp_nlp_reg_project_opts *>(fixture.options->regularize)->epsilon);
  out << ",\"hessian_before\":"; fault_matrices(out, h);
  out << ",\"hessian_after\":"; fault_matrices(out, fixture.hessians());
  out << ",\"dynamics_a\":"; fault_matrices(out, a);
  out << ",\"dynamics_b\":"; fault_matrices(out, b);
  out << ",\"event\":{\"active_steps\":" << event.active_steps
      << ",\"valid\":" << (event.valid ? "true" : "false")
      << ",\"projected\":" << (event.projected ? "true" : "false")
      << ",\"failure_reason\":" << std::quoted(event.failure_reason)
      << ",\"hessian_before\":"; fault_matrices(out, event.hessian_before);
  out << ",\"hessian_after\":"; fault_matrices(out, event.hessian_after);
  out << ",\"dynamics_a\":"; fault_matrices(out, event.dynamics_a);
  out << ",\"dynamics_b\":"; fault_matrices(out, event.dynamics_b);
  out << ",\"reduced_before\":"; fault_numbers(out, event.reduced_before);
  out << ",\"reduced_after\":"; fault_numbers(out, event.reduced_after);
  out << "}}\n";
  exclusive_fault("N" + std::to_string(fixture.n) + "_" + name, out.str());
}

template<typename T>
void field_fault(const std::string & name, Fixture & fixture, T & field, T fault,
  const std::string & expected_reason, bool lhs)
{
  RestoreField<T> restore(field, fault);
  failed_case(name, fixture, expected_reason, lhs);
}
}  // namespace shrinking_math

TEST(TerminalShrinkingHorizonMath, EveryActualHorizonContainsApplicableFaultsWithoutAnyQpWrites)
{
  namespace math = shrinking_math;
  int total_cases = 0;
  for (int n = 1; n <= 20; ++n) {
    SCOPED_TRACE(n);
    int cases = 0;
    for (const std::string name : {"nan_hessian", "inf_hessian", "nan_a", "inf_a", "nan_b", "inf_b",
        "initial_missing_nbxe", "initial_extra_nbue", "initial_extra_nge",
        "duplicate_idxe", "duplicate_idxb", "missing_idxb_state", "idxe_general_constraint", "idxe_out_of_range",
        "project_memory_pointer", "project_epsilon", "injected_failure",
        "finite_reduced_overflow", "finite_absolute_row_sum_overflow", "finite_tangent_overflow"})
    {
      if (n == 1 && name == "finite_tangent_overflow") {continue;}
      SCOPED_TRACE(name);
      math::Fixture fixture(n);
      const bool lhs = (n + cases) % 2 != 0;
      if (name == "nan_hessian" || name == "inf_hessian") {
        const int stage = std::min(n, 7);
        math::field_fault(name, fixture, BLASFEO_DMATEL(&fixture.qp->RSQrq[stage], 5, 2),
          name == "nan_hessian" ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity(),
          "nonfinite curvature Hessian", lhs);
      } else if (name == "nan_a" || name == "inf_a" || name == "nan_b" || name == "inf_b") {
        const int stage = std::min(n - 1, 4);
        const bool a = name.back() == 'a';
        math::field_fault(name, fixture, BLASFEO_DMATEL(&fixture.qp->BAbt[stage], a ? 7 : 2, 7),
          name.find("nan_") == 0U ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity(),
          "nonfinite curvature dynamics", lhs);
      } else if (name == "initial_missing_nbxe") {
        math::field_fault(name, fixture, fixture.qp->dim->nbxe[0], 13, "grid/equality/epsilon", lhs);
      } else if (name == "initial_extra_nbue" || name == "initial_extra_nge") {
        auto & field = name == "initial_extra_nbue" ? fixture.qp->dim->nbue[0] : fixture.qp->dim->nge[0];
        math::field_fault(name, fixture, field, 1, "stage/memory layout mismatch", lhs);
      } else if (name == "duplicate_idxe") {
        math::field_fault(name, fixture, fixture.qp->idxe[0][13], fixture.qp->idxe[0][0], "exactly once", lhs);
      } else if (name == "duplicate_idxb" || name == "missing_idxb_state") {
        math::field_fault(name, fixture, fixture.qp->idxb[0][13],
          name == "duplicate_idxb" ? fixture.qp->idxb[0][0] : 3, "exactly once", lhs);
      } else if (name == "idxe_general_constraint" || name == "idxe_out_of_range") {
        math::field_fault(name, fixture, fixture.qp->idxe[0][13], fixture.qp->dim->nb[0] +
          (name == "idxe_out_of_range" ? fixture.qp->dim->ng[0] : 0), "index out of range", lhs);
      } else if (name == "project_memory_pointer") {
        auto * reg = static_cast<ocp_nlp_reg_project_memory *>(fixture.memory->regularize_mem);
        math::field_fault(name, fixture, reg->RSQrq[n], static_cast<blasfeo_dmat *>(nullptr),
          "stage/memory layout mismatch", lhs);
      } else if (name == "project_epsilon") {
        auto * opts = static_cast<ocp_nlp_reg_project_opts *>(fixture.options->regularize);
        math::field_fault(name, fixture, opts->epsilon, 2.0e-4, "grid/equality/epsilon", lhs);
      } else if (name == "injected_failure") {
        math::failed_case(name, fixture, "FAULT_INJECTION", lhs, true);
      } else {
        math::RestoreNumerics restore(fixture);
        fixture.set_hessians(0.0, 0.0);
        for (int k = 0; k < n; ++k) {
          std::vector<double> a(14 * 14, 0.0), b(14 * 4, 0.0);
          if (name == "finite_tangent_overflow") {
            if (k == 0) {b[0] = 1.0e200;}
            if (k == 1) {a[0] = 1.0e200;}
          } else {
            for (int j = 0; j < 14; ++j) {a[static_cast<std::size_t>(j + 14 * j)] = 1.0;}
            if (name == "finite_reduced_overflow") {if (k == 0) {b[0] = 1.0e200;}}
            else {for (int j = 0; j < 4; ++j) {b[static_cast<std::size_t>(14 * j)] = 1.0;}}
          }
          fixture.set_dynamics(k, a, b);
        }
        if (name != "finite_tangent_overflow") {
          // 5e307使N1的4项绝对行和也overflow，2*5e307对称化中间量仍有限。
          BLASFEO_DMATEL(&fixture.qp->RSQrq[n], 0, 0) =
            name == "finite_absolute_row_sum_overflow" ? 5.0e307 : 1.0;
        }
        math::failed_case(name, fixture, name == "finite_tangent_overflow" ? "tangent overflow" :
          (name == "finite_reduced_overflow" ? "nonfinite reduced curvature" : "norm overflow"), lhs);
      }
      fixture.inspect_layout();
      ++cases;
    }
    // 每个后续节点的三种额外等式都必须拒绝；包含实际终端N，防止循环止于N-1。
    for (int stage = 1; stage <= n; ++stage) {
      for (const std::string kind : {"nbxe", "nbue", "nge"}) {
        const std::string name = "postinitial_" + kind + "_stage" + std::to_string(stage);
        SCOPED_TRACE(name);
        math::Fixture fixture(n);
        auto & field = kind == "nbxe" ? fixture.qp->dim->nbxe[stage] :
          (kind == "nbue" ? fixture.qp->dim->nbue[stage] : fixture.qp->dim->nge[stage]);
        math::field_fault(name, fixture, field, 1, "stage/memory layout mismatch", (stage + n) % 2 != 0);
        fixture.inspect_layout();
        ++cases;
      }
    }
    const int expected = (n == 1 ? 19 : 20) + 3 * n;
    EXPECT_EQ(cases, expected);
    total_cases += cases;
    std::ostringstream out;
    out << "{\"schema\":\"terminal-shrinking-fault-coverage-v1\",\"N\":" << n
        << ",\"NLP_solves\":0,\"QP_solves\":0,\"expected_cases\":" << expected << ",\"recorded_cases\":" << cases
        << ",\"postinitial_stages_checked\":" << n
        << ",\"finite_tangent_overflow\":" << std::quoted(n == 1 ?
        "NOT_APPLICABLE: finite A0 times fixed zero tangent plus finite B0 cannot overflow" : "REQUIRED_CASE")
        << ",\"N20_legacy_faults\":\"Unchanged original suite remains separately required\"}\n";
    math::exclusive_fault("N" + std::to_string(n) + "_coverage", out.str());
  }
  EXPECT_EQ(total_cases, 1029);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
