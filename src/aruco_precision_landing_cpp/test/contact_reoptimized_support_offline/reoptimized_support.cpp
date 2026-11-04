// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "reoptimized_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <stdexcept>

namespace aruco_precision_landing_cpp::reoptimized_support_offline
{
namespace
{
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
constexpr double kTolerance=1e-9;
constexpr int kMaxPivots=100;
double seconds(Clock::time_point begin)
{return std::chrono::duration<double>(Clock::now()-begin).count();}
}
Session::Session(const native_support_offline::Problem & p,
  const std::vector<std::vector<double>> & seeds) : cache_(p,seeds),original_(p),original_rows_(p.b.size())
{
  const int n=p.columns,m=original_rows_;
  a_=Eigen::MatrixXd::Zero(m+2*n,n);b_=Eigen::VectorXd::Ones(m+2*n);
  for(int i=0;i<m;++i) {b_[i]=p.b[i];for(int j=0;j<n;++j) {a_(i,j)=p.a[i*n+j];}}
  for(int j=0;j<n;++j) {a_(m+2*j,j)=1.;a_(m+2*j+1,j)=-1.;}
}
void Session::append(const native_support_offline::Problem & p)
{
  const int n=original_.columns;
  if(p.columns!=n || p.a.size()!=p.b.size()*static_cast<std::size_t>(n) ||
    p.b.size()>2048-original_.b.size() ||
    !std::all_of(p.a.begin(),p.a.end(),[](double v) {return std::isfinite(v);}) ||
    !std::all_of(p.b.begin(),p.b.end(),[](double v) {return std::isfinite(v);}))
  {throw std::invalid_argument("invalid append-only problem");}
  if(p.b.empty()) {return;}
  auto next=original_;next.a.insert(next.a.end(),p.a.begin(),p.a.end());
  next.b.insert(next.b.end(),p.b.begin(),p.b.end());
  const int old=a_.rows(),count=p.b.size();
  Eigen::MatrixXd a(old+count,n);Eigen::VectorXd b(old+count);
  a.topRows(old)=a_;b.head(old)=b_;
  for(int i=0;i<count;++i) {b[old+i]=p.b[i];for(int j=0;j<n;++j) {a(old+i,j)=p.a[i*n+j];}}
  // 初始box留在原索引；新观测放在末尾，旧稀疏证书/暖基无需重新解释。
  original_.a.swap(next.a);original_.b.swap(next.b);a_.swap(a);b_.swap(b);
}
void Session::tighten_bounds(const std::vector<int> & rows,const std::vector<double> & upper)
{
  if(rows.size()!=upper.size()) {throw std::invalid_argument("invalid RHS shape");}
  auto ordered=rows;std::sort(ordered.begin(),ordered.end());
  if(std::adjacent_find(ordered.begin(),ordered.end())!=ordered.end()) {throw std::invalid_argument("duplicate RHS row");}
  for(std::size_t k=0;k<rows.size();++k) {
    const int i=rows[k];if(i<0 || i>=static_cast<int>(original_.b.size()) ||
      !std::isfinite(upper[k]) || upper[k]>original_.b[i]) {throw std::invalid_argument("invalid monotone RHS");}
  }
  if(rows.empty()) {return;}
  auto original=original_.b;auto augmented=b_;
  for(std::size_t k=0;k<rows.size();++k) {
    const int i=rows[k];original[i]=upper[k];augmented[i<original_rows_?i:i+2*original_.columns]=upper[k];
  }
  original_.b.swap(original);b_.swap(augmented);
}
Result Session::support(const std::vector<double> & q)
{return support_impl<double>(q);}
Result Session::support_primal_candidate(const std::vector<double> & q,
  const std::vector<int> & rows)
{
  const auto begin=Clock::now();
  if(q.size()!=static_cast<std::size_t>(a_.cols()) ||
    !std::all_of(q.begin(),q.end(),[](double v) {return std::isfinite(v);}) ||
    !use_basis_candidate(rows)) {throw std::invalid_argument("invalid primal candidate");}
  auto out=support_impl<double>(q,true);out.total_s=seconds(begin);return out;
}
bool Session::use_basis_candidate(const std::vector<int> & rows)
{
  if(rows.size()!=static_cast<std::size_t>(a_.cols())) {return false;}
  auto candidate=rows;std::sort(candidate.begin(),candidate.end());
  if(candidate.front()<0 || candidate.back()>=a_.rows() ||
    std::adjacent_find(candidate.begin(),candidate.end())!=candidate.end()) {return false;}
  candidate=rows;warm_.swap(candidate);return true;
}
Result Session::support_precise(const std::vector<double> & q)
{return support_impl<long double>(q);}
template<typename Numeric> Result Session::support_impl(const std::vector<double> & q,
  bool allow_primal)
{
  using Matrix=Eigen::Matrix<Numeric,Eigen::Dynamic,Eigen::Dynamic>;
  using Vector=Eigen::Matrix<Numeric,Eigen::Dynamic,1>;
  const auto begin=Clock::now();Result out;
  // 原固定缓存及box已给出有效上界；所有后续数值停机都不能丢弃这个证书。
  out.certificate=cache_.support(q);out.final_bound=out.certificate.bound;out.cache_s=seconds(begin);
  if(std::all_of(q.begin(),q.end(),[](double x) {return x==0.;})) {
    out.stop=Stop::kZero;out.total_s=seconds(begin);return out;
  }
  const int n=a_.cols();const Eigen::Map<const Eigen::VectorXd> original_objective(q.data(),n);
  const auto & objective=original_objective.template cast<Numeric>();
  const auto & numeric_a=a_.template cast<Numeric>();const auto & numeric_b=b_.template cast<Numeric>();
  std::vector<int> rows;Matrix inverse;Vector primal,lambda;
  const auto factor=[&](const std::vector<int> & ids) {
      const auto start=Clock::now();bool valid=false;
      if(static_cast<int>(ids.size())==n) {
        Matrix b(n,n);Vector rhs(n);
        for(int i=0;i<n;++i) {b.row(i)=numeric_a.row(ids[i]);rhs[i]=numeric_b[ids[i]];}
        const Eigen::FullPivLU<Matrix> lu(b);
        if(lu.rank()==n) {
          inverse=lu.inverse();primal=inverse*rhs;lambda=inverse.transpose()*objective;
          valid=inverse.allFinite() && primal.allFinite() && lambda.allFinite();
        }
      }
      out.basis_s+=seconds(start);return valid;
    };
  const auto acceptable=[&]() {return lambda.minCoeff()>=-kTolerance;};
  bool primal_mode=false;
  if(!warm_.empty() && factor(warm_)) {
    if(acceptable()) {rows=warm_;out.initial=0;}
    else if(allow_primal) {
      const Vector violation=numeric_a*primal-numeric_b;
      if(violation.allFinite() && violation.maxCoeff()<=kTolerance) {
        rows=warm_;out.initial=3;primal_mode=true;
      }
    }
  }
  if(rows.empty() && out.certificate.size==n) {
    std::vector<int> candidate(out.certificate.rows.begin(),out.certificate.rows.begin()+n);
    if(factor(candidate) && acceptable()) {rows=std::move(candidate);out.initial=1;}
  }
  if(rows.empty()) {
    for(int j=0;j<n;++j) {rows.push_back(original_rows_+2*j+(q[j]<0.));}
    out.initial=2;
    if(!factor(rows) || !acceptable()) {out.total_s=seconds(begin);return out;}
  }
  std::set<std::vector<int>> visited;
  while(true) {
    auto canonical=rows;std::sort(canonical.begin(),canonical.end());
    if(!visited.insert(canonical).second) {out.stop=Stop::kCycle;break;}
    warm_=rows;
    const auto certify=Clock::now();
    try {
      cached_basis_offline::Bound candidate;candidate.size=n;std::array<I,7> columns{};I rhs;
      for(int i=0;i<n;++i) {
        const double weight=std::max(Numeric(0.),lambda[i]);if(lambda[i]<0.) {++out.clipped;}
        candidate.rows[i]=rows[i];candidate.weights[i]=weight;rhs=rhs+I(weight)*I(b_[rows[i]]);
        for(int j=0;j<n;++j) {columns[j]=columns[j]+I(weight)*I(a_(rows[i],j));}
      }
      I value=rhs;for(int j=0;j<n;++j) {value=value+I((I(q[j])-columns[j]).magnitude());}
      candidate.bound=value.hi;if(candidate.bound<out.certificate.bound) {out.certificate=candidate;}
    }catch(const std::runtime_error &) {}
    out.certify_s+=seconds(certify);
    const auto scan=Clock::now();const Vector violation=numeric_a*primal-numeric_b;int enter=-1;
    if(!violation.allFinite()) {out.scan_s+=seconds(scan);out.stop=Stop::kNumerical;break;}
    out.max_violation=std::max(Numeric(0.),violation.maxCoeff());out.primal.assign(primal.data(),primal.data()+n);
    Numeric largest=kTolerance;
    // 最大违反避免逐条走松历史面；相同违反量保持最小原行索引。
    for(int i=0;i<violation.size();++i) {
      if(violation[i]>largest) {largest=violation[i];enter=i;}
    }
    out.scan_s+=seconds(scan);
    if(primal_mode) {
      if(enter>=0) {out.stop=Stop::kNumerical;break;}
      if(acceptable()) {out.stop=Stop::kNumericOptimum;break;}
      if(out.pivots==kMaxPivots) {out.stop=Stop::kBudget;break;}
      const auto pivot=Clock::now();int leave=-1;Numeric lowest=-kTolerance;
      for(int i=0;i<n;++i) {
        if(lambda[i]<lowest || (lambda[i]==lowest && leave>=0 && rows[i]<rows[leave]))
        {lowest=lambda[i];leave=i;}
      }
      if(leave<0) {out.stop=Stop::kNumerical;break;}
      // 释放负乘子对应上侧面，沿可行顶点的相邻边增加目标，不再从box重启。
      const Vector direction=-inverse.col(leave),slopes=numeric_a*direction;
      Numeric theta=std::numeric_limits<Numeric>::infinity();enter=-1;
      if(slopes.allFinite()) {for(int i=0;i<slopes.size();++i) {
          // 基面理论斜率为0或-1；舍入噪声不能让已有基面再次进入。
          if(slopes[i]<=0. || std::find(rows.begin(),rows.end(),i)!=rows.end()) {continue;}
          const Numeric ratio=std::max(Numeric(0.),-violation[i])/slopes[i];
          if(std::isfinite(ratio) && (ratio<theta || (ratio==theta && (enter<0 || i<enter))))
          {
            // 更松的同法向面由保留基面蕴含；其理论零斜率不能被舍入噪声选入。
            bool redundant=std::any_of(rows.begin(),rows.end(),[&](int row) {
              return row!=rows[leave] && numeric_b[i]>=numeric_b[row] &&
                (numeric_a.row(i).array()==numeric_a.row(row).array()).all();
            });
            // 两个保留基面的对称中点也可能冗余；只用同值/相反数证明精确平均，避免舍入等同。
            for(int first=0;first<n && !redundant;++first) {
              if(first==leave || b_[i]<b_[rows[first]]) {continue;}
              for(int second=first+1;second<n && !redundant;++second) {
                if(second==leave || b_[i]<b_[rows[second]]) {continue;}
                bool midpoint=true;
                for(int j=0;j<n;++j) {
                  const double x=a_(rows[first],j),y=a_(rows[second],j),z=a_(i,j);
                  if(!((z==x && z==y) || (z==0. && x==-y))) {midpoint=false;break;}
                }
                redundant=midpoint;
              }
            }
            if(redundant) {continue;}theta=ratio;enter=i;
          }
      }}
      out.pivot_s+=seconds(pivot);
      if(enter<0) {out.stop=Stop::kNumerical;break;}
      rows[leave]=enter;++out.pivots;
      if(!factor(rows)) {out.stop=Stop::kNumerical;break;}
      continue;
    }
    if(enter<0) {out.stop=Stop::kNumericOptimum;break;}
    if(out.pivots==kMaxPivots) {out.stop=Stop::kBudget;break;}
    const auto pivot=Clock::now();const Eigen::Matrix<Numeric,1,Eigen::Dynamic> l=numeric_a.row(enter)*inverse;
    Numeric theta=std::numeric_limits<Numeric>::infinity();int leave=-1;
    for(int k=0;k<n;++k) {
      if(l[k]<=0. || !std::isfinite(l[k])) {continue;}
      const Numeric ratio=std::max(Numeric(0.),lambda[k])/l[k];
      if(std::isfinite(ratio) && (ratio<theta || (ratio==theta && (leave<0 || rows[k]<rows[leave]))))
      {theta=ratio;leave=k;}
    }
    out.pivot_s+=seconds(pivot);
    if(leave<0) {out.stop=Stop::kNumerical;break;}
    rows[leave]=enter;++out.pivots;
    if(!factor(rows) || !acceptable()) {out.stop=Stop::kNumerical;break;}
  }
  out.final_bound=out.certificate.bound;
  if(out.stop!=Stop::kZero && out.stop!=Stop::kNumericOptimum) {
    // 仅用原约束/固定profile求一次；失效值不参与选择，完整dual留给独立核验。
    const auto backend_start=Clock::now();out.backend_attempted=true;
    out.backend=native_support_offline::solve(original_,q,false);
    out.backend_whole_s=seconds(backend_start);
    if(out.backend.valid && out.backend.certified_bound<out.final_bound) {
      out.final_bound=out.backend.certified_bound;out.used_backend=true;
    }
  }
  out.total_s=seconds(begin);return out;
}
}
