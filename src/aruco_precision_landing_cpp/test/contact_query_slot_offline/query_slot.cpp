// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "query_slot.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace aruco_precision_landing_cpp::query_slot_offline
{
namespace
{
using Clock=std::chrono::steady_clock;
using I=joint_strip_offline::Interval;
double seconds(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
constexpr double kTolerance=1e-9;
}
Support::Support(const native_support_offline::Problem & p):solver_(p,{}),augmented_(p)
{
  for(int j=0;j<p.columns;++j) {for(int sign:{1,-1}) {
      for(int k=0;k<p.columns;++k) {augmented_.a.push_back(k==j?sign:0.);}
      augmented_.b.push_back(1.);
  }}
}
void Support::append(const native_support_offline::Problem & p)
{
  if(p.columns!=augmented_.columns || p.a.size()!=p.b.size()*p.columns ||
    p.b.size()>2048-solver_.problem().b.size() ||
    !std::all_of(p.a.begin(),p.a.end(),[](double x) {return std::isfinite(x);}) ||
    !std::all_of(p.b.begin(),p.b.end(),[](double x) {return std::isfinite(x);}))
  {throw std::invalid_argument("invalid slot append");}
  if(p.b.empty()) {return;}
  auto next=augmented_;next.a.insert(next.a.end(),p.a.begin(),p.a.end());next.b.insert(next.b.end(),p.b.begin(),p.b.end());
  solver_.append(p);augmented_.a.swap(next.a);augmented_.b.swap(next.b);
}
void Support::tighten_bounds(const std::vector<int> & rows,const std::vector<double> & upper)
{
  if(rows.size()!=upper.size()) {throw std::invalid_argument("invalid RHS shape");}
  if(rows.empty()) {return;}
  auto next=augmented_.b;std::array<Eigen::VectorXd,22> points;
  for(std::size_t k=0;k<rows.size();++k) {
    const int i=rows[k];if(i<0 || i>=static_cast<int>(solver_.problem().b.size())) {throw std::invalid_argument("invalid RHS row");}
    next[i<solver_.initial_rows()?i:i+2*augmented_.columns]=upper[k];
  }
  for(std::size_t k=0;k<slots_.size();++k) {
    const auto & b=slots_[k];if(!b.valid) {continue;}
    Eigen::VectorXd rhs(b.rows.size());for(std::size_t i=0;i<b.rows.size();++i) {rhs[i]=next[b.rows[i]];}
    points[k]=b.inverse*rhs;
  }
  // Session先验证整个单调批次再提交；其后仅无分配swap，不留下半更新槽。
  solver_.tighten_bounds(rows,upper);augmented_.b.swap(next);
  for(std::size_t k=0;k<slots_.size();++k) {
    auto & b=slots_[k];if(!b.valid) {continue;}
    b.primal.swap(points[k]);b.valid=b.primal.allFinite();b.checked=0;b.max_violation=0.;
  }
}
bool Support::prepare(Basis & b,const std::vector<int> & rows)
{
  const int n=augmented_.columns;if(rows.size()!=static_cast<std::size_t>(n)) {return false;}
  Eigen::MatrixXd matrix(n,n);Eigen::VectorXd rhs(n);
  for(int i=0;i<n;++i) {
    if(rows[i]<0 || rows[i]>=static_cast<int>(augmented_.b.size())) {return false;}
    for(int j=0;j<n;++j) {matrix(i,j)=augmented_.a[rows[i]*n+j];}rhs[i]=augmented_.b[rows[i]];
  }
  const Eigen::FullPivLU<Eigen::MatrixXd> lu(matrix);if(lu.rank()!=n) {return false;}
  Basis next;next.rows=rows;next.inverse=lu.inverse();next.primal=next.inverse*rhs;
  if(!next.inverse.allFinite() || !next.primal.allFinite()) {return false;}
  for(std::size_t i=0;i<augmented_.b.size();++i) {
    double value=-augmented_.b[i];for(int j=0;j<n;++j) {value+=augmented_.a[i*n+j]*next.primal[j];}
    if(!std::isfinite(value) || value>kTolerance) {return false;}next.max_violation=std::max(next.max_violation,value);
  }
  next.checked=augmented_.b.size();next.valid=true;b=std::move(next);return true;
}
bool Support::prime(std::size_t slot,const std::vector<int> & rows)
{
  if(slot>=slots_.size()) {throw std::invalid_argument("invalid prime slot");}
  return prepare(slots_[slot],rows);
}
std::vector<double> Support::numeric_point(std::size_t slot) const
{
  if(slot>=slots_.size()) {throw std::invalid_argument("invalid proposal slot");}
  const auto & b=slots_[slot];
  if(!b.valid || b.checked!=augmented_.b.size() || b.primal.size()!=augmented_.columns || !b.primal.allFinite()) {return {};}
  return {b.primal.data(),b.primal.data()+b.primal.size()};
}
Result Support::support(std::size_t slot,const std::vector<double> & q,bool feasible_transfer)
{
  if(slot>=slots_.size() || q.size()!=static_cast<std::size_t>(augmented_.columns) ||
    !std::all_of(q.begin(),q.end(),[](double v) {return std::isfinite(v);}))
  {throw std::invalid_argument("invalid query slot/direction");}
  const auto begin=Clock::now();Result out;auto & b=slots_[slot];const int n=augmented_.columns;
  bool primal_candidate=false;
  if(b.valid) {
    bool feasible=true;
    // 同A的RHS更新已重算顶点并清零checked；否则只查新面，不承担外界证明。
    for(std::size_t i=b.checked;i<augmented_.b.size();++i) {
      double value=-augmented_.b[i];for(int j=0;j<n;++j) {value+=augmented_.a[i*n+j]*b.primal[j];}
      ++out.new_rows_checked;if(!std::isfinite(value) || value>kTolerance) {feasible=false;break;}
    }
    if(feasible) {b.checked=augmented_.b.size();}
    const Eigen::Map<const Eigen::VectorXd> direction(q.data(),n);const Eigen::VectorXd lambda=b.inverse.transpose()*direction;
    out.check_s=seconds(begin);
    const bool dual_ok=lambda.allFinite() && lambda.minCoeff()>=-kTolerance;
    primal_candidate=feasible && !dual_ok;
    if(feasible && dual_ok) {
      const auto start=Clock::now();cached_basis_offline::Bound candidate;candidate.size=n;std::array<I,7> columns{};I rhs,box;
      for(int i=0;i<n;++i) {
        const double weight=std::max(0.,lambda[i]);candidate.rows[i]=b.rows[i];candidate.weights[i]=weight;
        rhs=rhs+I(weight)*I(augmented_.b[b.rows[i]]);
        for(int j=0;j<n;++j) {columns[j]=columns[j]+I(weight)*I(augmented_.a[b.rows[i]*n+j]);}
      }
      I upper=rhs;for(int j=0;j<n;++j) {upper=upper+I((I(q[j])-columns[j]).magnitude());box=box+I(std::abs(q[j]));}
      candidate.bound=upper.hi;if(box.hi<candidate.bound) {candidate={};candidate.bound=box.hi;}
      out.certificate=candidate;out.upper=candidate.bound;out.cached=true;out.certify_s=seconds(start);out.total_s=seconds(begin);return out;
    }
  }
  const auto start=Clock::now();out.used_fallback=true;
  // 新面可能切掉旧顶点；该方向的原基仍比另一槽的全局末基更适合作重优化候选。
  if(primal_candidate) {out.fallback=solver_.support_primal_candidate(q,b.rows);}
  else {
    Basis transferred;
    if(feasible_transfer) {
      const auto check=Clock::now();out.transfer_checked=true;
      out.transferred=prepare(transferred,solver_.warm_rows());out.transfer_check_s=seconds(check);
    }
    // 数值全行可行只选择已有原始路径；返回仍按当前原行与box外向认证。
    if(out.transferred) {out.fallback=solver_.support_primal_candidate(q,transferred.rows);}
    else {
      if(b.valid) {solver_.use_basis_candidate(b.rows);}
      out.fallback=solver_.support(q);
    }
  }
  out.certificate=out.fallback.certificate;out.upper=out.fallback.final_bound;
  if(out.fallback.backend_attempted && out.fallback.backend.valid) {
    // 后端已找到更好的候选；旧warm可能仍是数值失败顶点，不能只反复缓存旧warm。
    try {
      cached_basis_offline::Cache candidate(solver_.problem(),{out.fallback.backend.dual});
      const auto selected=candidate.support(q);
      if(selected.size==n) {
        std::vector<int> rows(selected.rows.begin(),selected.rows.begin()+n);
        for(int & id:rows) {if(id>=solver_.initial_rows()) {id+=2*n;}}
        out.backend_basis_prepared=prepare(b,rows);
      }
    }catch(const std::runtime_error &) {}  // 候选失败不丢弃当前已认证返回界。
  }
  if(!out.backend_basis_prepared) {prepare(b,solver_.warm_rows());}
  out.retighten_s=seconds(start);out.total_s=seconds(begin);return out;
}
}
