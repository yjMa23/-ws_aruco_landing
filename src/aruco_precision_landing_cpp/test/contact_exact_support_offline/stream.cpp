// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "exact_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace aruco_precision_landing_cpp::exact_support_offline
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

// 原固定numeric门只筛选发现质量，不声称此binary64点精确可行。
bool numeric_feasible(const n::Problem & problem,const std::vector<double> & point)
{
  if(point.size()!=static_cast<std::size_t>(problem.columns) || !finite(point)) {return false;}
  for(double x:point) {if(std::abs(x)-1.>kTolerance) {return false;}}
  for(std::size_t i=0;i<problem.b.size();++i) {
    double violation=-problem.b[i];
    for(int j=0;j<problem.columns;++j) {violation+=problem.a[i*problem.columns+j]*point[j];}
    if(!std::isfinite(violation) || violation>kTolerance) {return false;}
  }
  return true;
}

struct NumericBasis
{
  bool feasible{false};
  std::string reason;
  std::vector<int> rows;
  std::vector<double> point,lambda;
};

/**
 * @brief 仅从实际当前行重新factor数值点/乘子，不认证或截断乘子。
 * @param augmented 完整当前物理行及稳定box行。@param q 本次有限方向。
 * @param rows 本次实际末基ID。@return raw与全行numeric状态，失败保留可得原件。
 * @throws 分配异常沿调用者失败合同上抛，无数据或控制副作用。
 */
NumericBasis fresh_numeric(const n::Problem & augmented,const std::vector<double> & q,
  const std::vector<int> & rows)
{
  NumericBasis out;out.rows=rows;const int n=augmented.columns;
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
  out.feasible=numeric_feasible(augmented,out.point);
  out.reason=out.feasible?"NUMERIC_BASIS_ACCEPTED":"BASIS_FULL_PRIMAL";
  // lambda只作原raw诊断。其负值/微负不阻止独立exact构造。
  return out;
}

/** @brief 统一exact入口；完整raw在外层先保存，绝不消费数值lambda作新权重。 */
bool construct_if_eligible(const n::Problem & augmented,const std::vector<double> & q,
  const NumericBasis & basis,SupportResult & out)
{
  if(out.discovery.stop!=r::Stop::kNumericOptimum || !basis.feasible) {return false;}
  out.exact=construct(augmented,q,basis.rows);
  return out.exact.valid;
}

double backend_certificate(const n::Problem & problem,const std::vector<double> & q,
  const std::vector<double> & weights)
{
  std::array<I,7> columns{};I rhs;
  for(std::size_t i=0;i<problem.b.size();++i) {
    const I weight(weights[i]);rhs=rhs+weight*I(problem.b[i]);
    for(int j=0;j<problem.columns;++j) {columns[j]=columns[j]+weight*I(problem.a[i*problem.columns+j]);}
  }
  I upper=rhs;
  for(int j=0;j<problem.columns;++j) {upper=upper+I((I(q[j])-columns[j]).magnitude());}
  return upper.hi;
}

/** @brief Session原尝试和外层守门共用一次实际backend预算，保留失败原raw。 */
template<typename Solver> const n::Result & backend_once(const n::Problem & problem,
  const std::vector<double> & q,SupportResult & out,Solver solve)
{
  if(out.discovery.backend_attempted) {return out.discovery.backend;}
  if(!out.guard_backend_attempted) {
    out.guard_backend_attempted=true;out.guard_backend=solve(problem,q);
  }
  return out.guard_backend;
}

struct BackendCheck
{
  bool valid{false};
  std::string reason;
  double bound{std::numeric_limits<double>::quiet_NaN()};
};
BackendCheck strict_backend(const n::Problem & problem,const std::vector<double> & q,
  const n::Result & raw)
{
  BackendCheck out;
  if(!raw.valid || raw.status!=0 || raw.iterations<0 || raw.iterations>100)
  {out.reason="BACKEND_STATUS";return out;}
  if(raw.dual.size()!=problem.b.size() || !finite(raw.dual) ||
    std::any_of(raw.dual.begin(),raw.dual.end(),[](double v) {return v<0.;}))
  {out.reason="BACKEND_RAW_DUAL";return out;}
  if(!numeric_feasible(problem,raw.primal)) {out.reason="BACKEND_FULL_PRIMAL";return out;}
  try {out.bound=backend_certificate(problem,q,raw.dual);}
  catch(const std::runtime_error &) {out.reason="BACKEND_CERTIFICATE";return out;}
  out.valid=true;out.reason="BACKEND_ACCEPTED";return out;
}
}

Stream::Stream(const n::Problem & problem,bool joint)
: problem_(problem),augmented_(problem),session_(problem,{}),joint_(joint)
{
  if(problem.columns!=2 && problem.columns!=7) {throw std::invalid_argument("invalid exact stream columns");}
  // 不可变P中的行与原Session一致：m个物理行后每列正/负box行。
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
  {throw std::invalid_argument("invalid exact stream objective");}
  if(std::all_of(q.begin(),q.end(),[](double v) {return v==0.;})) {
    out.valid=true;out.bound=0.;out.reason="ZERO_DIRECTION";out.total_s=seconds(begin);return out;
  }
  // carry只含本不可变版本已全行核过的实际行ID；Session本q重新factor/scan。
  const bool use_carry=joint_ && !carry_.empty();
  out.discovery=use_carry?session_.support_primal_candidate(q,carry_):session_.support(q);
  const auto basis=fresh_numeric(augmented_,q,session_.warm_rows());
  out.raw_rows=basis.rows;out.raw_lambda=basis.lambda;out.raw_primal=basis.point;
  if(construct_if_eligible(augmented_,q,basis,out)) {
    out.valid=true;out.reason="EXACT_BASIS_CONSTRUCTION";out.rows=out.exact.rows;
    out.weights=out.exact.weights;out.primal=basis.point;out.bound=out.exact.bound;carry_=basis.rows;
    out.total_s=seconds(begin);return out;
  }
  carry_.clear();
  const std::string failure=out.discovery.stop!=r::Stop::kNumericOptimum?
    "DISCOVERY_NOT_OPTIMAL":(!basis.feasible?basis.reason:out.exact.reason);
  const auto & raw=backend_once(problem_,q,out,[](const n::Problem & problem,const std::vector<double> & objective) {
      return n::solve(problem,objective,false);
    });
  const auto checked=strict_backend(problem_,q,raw);
  out.reason=failure+":"+checked.reason;
  if(checked.valid) {
    out.valid=true;out.selected_backend=true;out.rows.resize(problem_.b.size());
    std::iota(out.rows.begin(),out.rows.end(),0);
    out.weights=raw.dual;out.primal=raw.primal;out.bound=checked.bound;
    // 当次Cache仅发现行ID；其clip/min和逆不进入新证书或下一query状态。
    try {
      const cached_basis_offline::Cache candidate(problem_,{raw.dual});
      const auto found=candidate.support(q);
      if(found.size==problem_.columns) {
        const std::vector<int> rows(found.rows.begin(),found.rows.begin()+found.size);
        if(fresh_numeric(augmented_,q,rows).feasible) {carry_=rows;}
      }
    }catch(const std::runtime_error &) {}
  }
  out.total_s=seconds(begin);return out;
}
}
