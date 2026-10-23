// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "joint_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace aruco_precision_landing_cpp::primal_stream_offline
{
namespace
{
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
constexpr double kTolerance=1e-9;
double seconds(Clock::time_point begin)
{return std::chrono::duration<double>(Clock::now()-begin).count();}
bool finite(const std::vector<double> & values)
{return std::all_of(values.begin(),values.end(),[](double v) {return std::isfinite(v);});}

// 这里只筛选数值顶点；不能把1e-9容差用作精确非空证明。
bool numeric_feasible(const n::Problem & p,const std::vector<double> & point)
{
  if(point.size()!=static_cast<std::size_t>(p.columns) || !finite(point)) {return false;}
  for(double x:point) {if(std::abs(x)-1.>kTolerance) {return false;}}
  for(std::size_t i=0;i<p.b.size();++i) {
    double violation=-p.b[i];
    for(int j=0;j<p.columns;++j) {violation+=p.a[i*p.columns+j]*point[j];}
    if(!std::isfinite(violation) || violation>kTolerance) {return false;}
  }
  return true;
}

// 所有乘子先严格检查原符号；本函数没有截负、旧bound或取min路径。
double certificate(const n::Problem & p,const std::vector<double> & q,
  const std::vector<int> & rows,const std::vector<double> & weights)
{
  if(rows.size()!=weights.size() || !finite(weights) ||
    std::any_of(weights.begin(),weights.end(),[](double v) {return v<0.;}))
  {throw std::runtime_error("invalid strict support weights");}
  std::array<I,7> columns{};I rhs;
  for(std::size_t i=0;i<rows.size();++i) {
    const int row=rows[i];
    if(row<0 || row>=static_cast<int>(p.b.size())) {throw std::runtime_error("invalid support row");}
    const I weight(weights[i]);rhs=rhs+weight*I(p.b[row]);
    for(int j=0;j<p.columns;++j) {columns[j]=columns[j]+weight*I(p.a[row*p.columns+j]);}
  }
  I upper=rhs;
  for(int j=0;j<p.columns;++j) {upper=upper+I((I(q[j])-columns[j]).magnitude());}
  return upper.hi;
}

struct FreshBasis
{
  bool feasible{false},valid{false};
  std::string reason;
  std::vector<int> rows;
  std::vector<double> point,lambda;
  double bound{std::numeric_limits<double>::quiet_NaN()};
};

/** @brief 对真实当前行ID重新factor；返回的原始lambda在严格拒绝时也保留。 */
FreshBasis fresh_basis(const n::Problem & augmented,const std::vector<double> & q,
  const std::vector<int> & rows)
{
  FreshBasis out;out.rows=rows;const int n=augmented.columns;
  auto ordered=rows;std::sort(ordered.begin(),ordered.end());
  if(static_cast<int>(rows.size())!=n || ordered.front()<0 ||
    ordered.back()>=static_cast<int>(augmented.b.size()) ||
    std::adjacent_find(ordered.begin(),ordered.end())!=ordered.end())
  {out.reason="BASIS_ROWS";return out;}
  Eigen::MatrixXd b(n,n);Eigen::VectorXd rhs(n);
  for(int i=0;i<n;++i) {
    rhs[i]=augmented.b[rows[i]];
    for(int j=0;j<n;++j) {b(i,j)=augmented.a[rows[i]*n+j];}
  }
  const Eigen::FullPivLU<Eigen::MatrixXd> lu(b);
  if(lu.rank()!=n) {out.reason="BASIS_RANK";return out;}
  const Eigen::Map<const Eigen::VectorXd> objective(q.data(),n);
  const Eigen::VectorXd point=lu.solve(rhs);
  const Eigen::VectorXd lambda=b.transpose().fullPivLu().solve(objective);
  out.point.assign(point.data(),point.data()+n);out.lambda.assign(lambda.data(),lambda.data()+n);
  if(!finite(out.point) || !finite(out.lambda)) {out.reason="BASIS_NONFINITE";return out;}
  out.feasible=numeric_feasible(augmented,out.point);
  if(!out.feasible) {out.reason="BASIS_FULL_PRIMAL";return out;}
  if(std::any_of(out.lambda.begin(),out.lambda.end(),[](double v) {return v<0.;}))
  {out.reason="NEGATIVE_FINAL_RAW";return out;}
  try {out.bound=certificate(augmented,q,rows,out.lambda);}
  catch(const std::runtime_error &) {out.reason="BASIS_CERTIFICATE";return out;}
  out.valid=true;out.reason="BASIS_ACCEPTED";return out;
}

/** @brief 内部Session和外层守门共享唯一后端预算；已执行的原raw绝不重算。 */
template<typename Solver> const n::Result & backend_once(const n::Problem & p,
  const std::vector<double> & q,SupportResult & out,Solver solve)
{
  if(out.discovery.backend_attempted) {return out.discovery.backend;}
  if(!out.guard_backend_attempted) {
    out.guard_backend_attempted=true;out.guard_backend=solve(p,q);
  }
  return out.guard_backend;
}

FreshBasis strict_backend(const n::Problem & p,const std::vector<double> & q,
  const n::Result & raw)
{
  FreshBasis out;out.point=raw.primal;out.lambda=raw.dual;
  if(!raw.valid || raw.status!=0 || raw.iterations<0 || raw.iterations>100)
  {out.reason="BACKEND_STATUS";return out;}
  if(raw.dual.size()!=p.b.size() || !finite(raw.dual) ||
    std::any_of(raw.dual.begin(),raw.dual.end(),[](double v) {return v<0.;}))
  {out.reason="BACKEND_RAW_DUAL";return out;}
  out.feasible=numeric_feasible(p,raw.primal);
  if(!out.feasible) {out.reason="BACKEND_FULL_PRIMAL";return out;}
  out.rows.resize(p.b.size());std::iota(out.rows.begin(),out.rows.end(),0);
  try {out.bound=certificate(p,q,out.rows,raw.dual);}
  catch(const std::runtime_error &) {out.reason="BACKEND_CERTIFICATE";return out;}
  out.valid=true;out.reason="BACKEND_ACCEPTED";return out;
}
}

Stream::Stream(const n::Problem & problem,bool joint)
: problem_(problem),augmented_(problem),session_(problem,{}),joint_(joint)
{
  // 索引与没有append的原Session相同：原m行后是每列的正、负unitbox面。
  for(int j=0;j<problem.columns;++j) {
    for(int sign:{1,-1}) {
      for(int k=0;k<problem.columns;++k) {augmented_.a.push_back(k==j?sign:0.);}
      augmented_.b.push_back(1.);
    }
  }
}

SupportResult Stream::support(const std::vector<double> & q)
{
  const auto begin=Clock::now();SupportResult out;
  if(q.size()!=static_cast<std::size_t>(problem_.columns) || !finite(q))
  {throw std::invalid_argument("invalid stream objective");}
  if(std::all_of(q.begin(),q.end(),[](double v) {return v==0.;})) {
    out.valid=true;out.bound=0.;out.reason="ZERO_DIRECTION";out.total_s=seconds(begin);return out;
  }
  // 对象内A/b不可变，carry已在入列时全行核过；Session本次仍重新factor/scan。
  // 只传行ID，不重复预扫、不保存旧逆或乘子，最终守门另行fresh认证。
  const bool use_carry=joint_ && !carry_.empty();
  out.discovery=use_carry?session_.support_primal_candidate(q,carry_):session_.support(q);
  const auto basis=fresh_basis(augmented_,q,session_.warm_rows());
  out.raw_rows=basis.rows;out.raw_lambda=basis.lambda;out.raw_primal=basis.point;
  if(out.discovery.stop==r::Stop::kNumericOptimum && basis.valid) {
    out.valid=true;out.reason=basis.reason;out.rows=basis.rows;out.weights=basis.lambda;
    out.primal=basis.point;out.bound=basis.bound;carry_=basis.rows;
    out.total_s=seconds(begin);return out;
  }
  carry_.clear();
  const std::string failure=out.discovery.stop==r::Stop::kNumericOptimum?
    basis.reason:"DISCOVERY_NOT_OPTIMAL";
  const auto & raw=backend_once(problem_,q,out,[](const n::Problem & p,const std::vector<double> & v) {
      return n::solve(p,v,false);
    });
  const auto fallback=strict_backend(problem_,q,raw);
  out.reason=failure+":"+fallback.reason;
  if(fallback.valid) {
    out.valid=true;out.selected_backend=true;out.rows=fallback.rows;out.weights=fallback.lambda;
    out.primal=fallback.point;out.bound=fallback.bound;
    // Cache仅发现本次完整backend的行ID；不读取其截负权重/上界作为新证书。
    try {
      const cached_basis_offline::Cache candidate(problem_,{raw.dual});
      const auto found=candidate.support(q);
      if(found.size==problem_.columns) {
        const std::vector<int> rows(found.rows.begin(),found.rows.begin()+found.size);
        if(fresh_basis(augmented_,q,rows).feasible) {carry_=rows;}
      }
    }catch(const std::runtime_error &) {}
  }
  out.total_s=seconds(begin);return out;
}
}
