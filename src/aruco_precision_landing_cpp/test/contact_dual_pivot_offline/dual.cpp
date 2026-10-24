// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "dual.hpp"
#include <cfenv>
#include <map>
#include <set>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::dual_pivot_offline
{
namespace
{
void need(bool ok,const char * reason) {if(!ok) {throw std::runtime_error(reason);}}
void within(d::Clock::time_point end) {need(d::Clock::now()<end,"DEADLINE");}
void environment() {need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0,"ROUNDING_ENVIRONMENT");}
}
Polytope::Polytope(const d::Model & model,d::Clock::time_point end):model_(model)
{
  const auto start=d::Clock::now();within(end);square_root_joint_support_offline::validate_problem(model.problem);need(model.id>=0&&model.axis>=0&&model.axis<6,"MODEL_IDENTITY");
  const auto & p=model.problem;const int n=p.columns,m=p.b.size();columns_=Eigen::MatrixXd::Zero(n,m+2*n);bounds_=Eigen::VectorXd::Ones(m+2*n);
  for(int row=0;row<m;++row) {within(end);bounds_[row]=p.b[row];for(int k=0;k<n;++k) {columns_(k,row)=p.a[row*n+k];}}
  for(int k=0;k<n;++k) {columns_(k,m+2*k)=1.;columns_(k,m+2*k+1)=-1.;}within(end);preparation_s_=std::chrono::duration<double>(d::Clock::now()-start).count();
}
Result Polytope::certify(const d::Query & query,const std::vector<int> & basis,const Eigen::VectorXd & values) const
{
  Result out;out.basis_rows=basis;std::map<int,double> weights;out.unitbox=true;
  for(std::size_t k=0;k<basis.size();++k) {need(std::isfinite(values[k])&&values[k]>=0.,"NEGATIVE_OR_NONFINITE_WEIGHT");if(values[k]!=0.) {weights[basis[k]]=values[k];out.unitbox&=basis[k]>=static_cast<int>(model_.problem.b.size());}}
  I sum=query.constant;for(double v:query.q) {out.residual.emplace_back(v);}
  for(const auto & item:weights) {out.rows.push_back(item.first);out.weights.push_back(item.second);const I weight(item.second);sum=sum+weight*I(bounds_[item.first]);
    for(int k=0;k<model_.problem.columns;++k) {out.residual[k]=out.residual[k]-weight*I(columns_(k,item.first));}}
  for(auto r:out.residual) {sum=sum+I(r.magnitude());}out.upper=sum.hi;out.valid=true;return out;
}
Result Polytope::support(const d::Query & query,d::Clock::time_point end) const
{
  const auto start=d::Clock::now();Result out;int steps=0;
  try {
    within(end);environment();const int n=model_.problem.columns,m=model_.problem.b.size(),count=bounds_.size();need(query.revision==model_.revision&&query.q.size()==static_cast<std::size_t>(n),"CURRENT_Q_VERSION");need(std::all_of(query.q.begin(),query.q.end(),[](double v){return std::isfinite(v);}),"NONFINITE_Q");
    const Eigen::Map<const Eigen::VectorXd> q(query.q.data(),n);std::vector<int> basis;for(int k=0;k<n;++k) {basis.push_back(m+2*k+(q[k]<0.));}out=certify(query,basis,q.cwiseAbs());const double initial=out.upper;std::set<std::vector<int>> visited;std::string reason="ITERATION_LIMIT";
    for(;steps<512;) {within(end);if(!visited.insert(basis).second) {reason="REPEATED_BASIS";break;}++steps;Eigen::MatrixXd matrix(n,n);Eigen::VectorXd cost(n);
      for(int k=0;k<n;++k) {matrix.col(k)=columns_.col(basis[k]);cost[k]=bounds_[basis[k]];}const Eigen::FullPivLU<Eigen::MatrixXd> lu(matrix);if(lu.rank()!=n) {reason="NUMERIC_RANK";break;}
      const Eigen::VectorXd x=lu.solve(q);if(!x.allFinite()||(x.array()<0.).any()) {reason="NUMERIC_NONNEGATIVITY";break;}
      // 浮点换基只提案；每步原行非负和全box残差独立认证，失败保留此前合法界。
      try {const auto candidate=certify(query,basis,x);if(candidate.upper<out.upper) {out=candidate;}}
      catch(const std::exception &) {within(end);reason="NUMERIC_CERTIFICATE";break;}
      if(std::all_of(query.q.begin(),query.q.end(),[](double v){return v==0.;})) {reason="ZERO_QUERY";break;}const Eigen::VectorXd y=matrix.transpose().fullPivLu().solve(cost);const Eigen::VectorXd dot=columns_.transpose()*y;
      if(!y.allFinite()||!dot.allFinite()) {reason="NUMERIC_REDUCED_COST";break;}int enter=-1;double lowest=0.;
      for(int row=0;row<count;++row) {if(std::find(basis.begin(),basis.end(),row)!=basis.end()) {continue;}const double reduced=bounds_[row]-dot[row];const double tolerance=64.*std::numeric_limits<double>::epsilon()*std::max({1.,std::abs(bounds_[row]),std::abs(dot[row])});
        if(reduced<-tolerance&&(enter<0||reduced<lowest)) {enter=row;lowest=reduced;}}
      if(enter<0) {reason="NUMERIC_STATIONARY";break;}const Eigen::VectorXd direction=lu.solve(columns_.col(enter));if(!direction.allFinite()) {reason="NUMERIC_DIRECTION";break;}int leave=-1;double ratio=INFINITY;
      for(int k=0;k<n;++k) {if(direction[k]<=0.) {continue;}const double value=x[k]/direction[k];if(std::isfinite(value)&&(value<ratio||(value==ratio&&(leave<0||basis[k]<basis[leave])))) {leave=k;ratio=value;}}
      if(leave<0) {reason="NO_FINITE_PIVOT";break;}basis[leave]=enter;
    }
    within(end);out.steps=steps;out.initial_upper=initial;out.reason=reason;
  }catch(const std::exception & e) {out.valid=false;out.steps=steps;out.reason=e.what();}
  out.total_s=std::chrono::duration<double>(d::Clock::now()-start).count();return out;
}
}
