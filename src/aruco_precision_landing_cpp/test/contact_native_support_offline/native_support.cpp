// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <hpipm_d_dense_qp_ipm.h>

namespace aruco_precision_landing_cpp::native_support_offline
{
namespace
{
using I = joint_strip_offline::Interval;
using Clock = std::chrono::steady_clock;
bool finite(const std::vector<double> & x)
{return std::all_of(x.begin(),x.end(),[](double y) {return std::isfinite(y);});}
void validate(const Problem & p,const std::vector<double> & q,bool phase)
{
  if(p.columns<1 || p.columns>7 || p.b.size()>2048 || p.a.size()!=p.b.size()*p.columns ||
    !finite(p.a) || !finite(p.b) || !finite(q) ||
    (phase ? (!q.empty() || p.b.empty()) : q.size()!=static_cast<std::size_t>(p.columns)))
  {throw std::invalid_argument("invalid halfspace LP input");}
}
double seconds(Clock::time_point begin,Clock::time_point end)
{return std::chrono::duration<double>(end-begin).count();}
}

double certify(const Problem & p,const std::vector<double> & raw,
  const std::vector<double> & q,bool phase)
{
  validate(p,q,phase);
  if(raw.size()!=p.b.size() || !finite(raw)) {throw std::invalid_argument("invalid LP dual");}
  I rhs,total;std::vector<I> columns(p.columns);
  for(std::size_t i=0;i<raw.size();++i) {
    const I lambda(std::max(0.,raw[i]));rhs=rhs+lambda*I(p.b[i]);total=total+lambda;
    for(int j=0;j<p.columns;++j) {columns[j]=columns[j]+lambda*I(p.a[i*p.columns+j]);}
  }
  if(phase) {
    if(total.lo<=0.) {throw std::runtime_error("phase dual total not certified positive");}
    I numerator=-rhs;
    for(const auto & column:columns) {numerator=numerator-I(column.magnitude());}
    return (numerator/total).lo;
  }
  I bound=rhs;
  for(int j=0;j<p.columns;++j) {bound=bound+I((I(q[j])-columns[j]).magnitude());}
  return bound.hi;
}

Result solve(const Problem & p,const std::vector<double> & q,bool phase)
{
  const auto begin=Clock::now();validate(p,q,phase);const int n=p.columns,m=p.b.size(),nv=n+phase;
  d_dense_qp_dim dim;std::vector<char> dim_mem(d_dense_qp_dim_memsize());
  d_dense_qp_dim_create(&dim,dim_mem.data());d_dense_qp_dim_set_all(nv,0,n,m,0,0,&dim);
  d_dense_qp qp;std::vector<char> qp_mem(d_dense_qp_memsize(&dim));d_dense_qp_create(&dim,&qp,qp_mem.data());
  std::vector<double> h(nv*nv,0.),g(nv,0.),c(m*nv),lower(n,-1.),upper(n,1.),lg(m,0.),mask(m,0.);std::vector<int> indexes(n);std::iota(indexes.begin(),indexes.end(),0);
  if(phase) {g[n]=1.;} else {for(int j=0;j<n;++j) {g[j]=-q[j];}}
  // HPIPM取column-major；下侧用mask关闭，δ不设box，保持原LP的真实可行域。
  for(int j=0;j<nv;++j) {for(int i=0;i<m;++i) {c[i+j*m]=j<n?p.a[i*n+j]:-1.;}}
  auto b=p.b;d_dense_qp_set_H(h.data(),&qp);d_dense_qp_set_g(g.data(),&qp);d_dense_qp_set_idxb(indexes.data(),&qp);d_dense_qp_set_lb(lower.data(),&qp);d_dense_qp_set_ub(upper.data(),&qp);
  if(m) {d_dense_qp_set_C(c.data(),&qp);d_dense_qp_set_lg(lg.data(),&qp);d_dense_qp_set_lg_mask(mask.data(),&qp);d_dense_qp_set_ug(b.data(),&qp);}
  d_dense_qp_sol sol;std::vector<char> sol_mem(d_dense_qp_sol_memsize(&dim));d_dense_qp_sol_create(&dim,&sol,sol_mem.data());
  d_dense_qp_ipm_arg arg;std::vector<char> arg_mem(d_dense_qp_ipm_arg_memsize(&dim));d_dense_qp_ipm_arg_create(&dim,&arg,arg_mem.data());d_dense_qp_ipm_arg_set_default(ROBUST,&arg);
  int max_iterations=100;double tolerance=1e-9;d_dense_qp_ipm_arg_set_iter_max(&max_iterations,&arg);d_dense_qp_ipm_arg_set_tol_stat(&tolerance,&arg);d_dense_qp_ipm_arg_set_tol_eq(&tolerance,&arg);d_dense_qp_ipm_arg_set_tol_ineq(&tolerance,&arg);d_dense_qp_ipm_arg_set_tol_comp(&tolerance,&arg);
  d_dense_qp_ipm_ws workspace;std::vector<char> ws_mem(d_dense_qp_ipm_ws_memsize(&dim,&arg));d_dense_qp_ipm_ws_create(&dim,&arg,&workspace,ws_mem.data());
  const auto prepared=Clock::now();d_dense_qp_ipm_solve(&qp,&sol,&arg,&workspace);const auto solved=Clock::now();Result out;d_dense_qp_ipm_get_status(&workspace,&out.status);d_dense_qp_ipm_get_iter(&workspace,&out.iterations);out.primal.resize(nv);out.dual.resize(m);d_dense_qp_sol_get_v(&sol,out.primal.data());if(m) {d_dense_qp_sol_get_lam_ug(&sol,out.dual.data());}
  if(out.status==0 && finite(out.primal) && finite(out.dual)) {
    try {out.certified_bound=certify(p,out.dual,q,phase);out.valid=std::isfinite(out.certified_bound);} catch(const std::runtime_error &) {}
  }
  const auto certified=Clock::now();out.prepare_s=seconds(begin,prepared);out.solve_s=seconds(prepared,solved);out.certify_s=seconds(solved,certified);out.total_s=seconds(begin,certified);return out;
}
}
