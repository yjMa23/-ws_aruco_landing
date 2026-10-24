// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "purify.hpp"
#include "../contact_square_root_joint_support_offline/witness.hpp"
#include <algorithm>
#include <numeric>
#include <stdexcept>
namespace aruco_precision_landing_cpp::positive_dual_offline
{
namespace
{
void need(bool value,const char * reason) {if(!value) {throw std::runtime_error(reason);}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}
bool finite(const std::vector<double> & v) {return std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});}
}
Result purify(const Problem & p,const std::vector<double> & q,const std::vector<double> & dual,
  double native_bound,Clock::time_point deadline)
{
  const auto start=Clock::now();Result out;
  try {
    within(deadline);square_root_joint_support_offline::validate_problem(p);const int n=p.columns,m=p.b.size();
    need(q.size()==static_cast<std::size_t>(n)&&dual.size()==p.b.size()&&finite(q)&&finite(dual)&&std::isfinite(native_bound),"INPUT_SHAPE_FINITE");
    need(std::all_of(dual.begin(),dual.end(),[](double w){return w>=0.;}),"NEGATIVE_INPUT_DUAL");auto weights=dual;
    if(std::count_if(weights.begin(),weights.end(),[](double x){return x>0.;})>n) {
      std::vector<int> order(m),basis;std::iota(order.begin(),order.end(),0);std::stable_sort(order.begin(),order.end(),[&](int a,int b){return dual[a]>dual[b];});
      for(int row:order) {within(deadline);Eigen::MatrixXd trial(n,basis.size()+1);
        for(std::size_t k=0;k<basis.size();++k) {for(int j=0;j<n;++j) {trial(j,k)=p.a[basis[k]*n+j];}}
        for(int j=0;j<n;++j) {trial(j,basis.size())=p.a[row*n+j];}
        if(trial.fullPivLu().rank()==trial.cols()) {basis.push_back(row);}if(basis.size()==static_cast<std::size_t>(n)) {break;}
      }
      need(basis.size()==static_cast<std::size_t>(n),"NO_FULL_RANK_BASIS");std::vector<bool> basic(m,false);for(int row:basis) {basic[row]=true;}
      Eigen::MatrixXd matrix(n,n),inverse;
      const auto refresh=[&]() {
          for(int k=0;k<n;++k) {for(int j=0;j<n;++j) {matrix(j,k)=p.a[basis[k]*n+j];}}
          const Eigen::FullPivLU<Eigen::MatrixXd> lu(matrix);need(lu.rank()==n,"BASIS_RANK");inverse=lu.inverse();need(inverse.allFinite(),"BASIS_NONFINITE");
        };refresh();
      for(int row=0;row<m;++row) {
        within(deadline);if(basic[row]||weights[row]==0.) {continue;}++out.steps;
        const Eigen::Map<const Eigen::VectorXd> column(p.a.data()+row*n,n);const Eigen::VectorXd v=inverse*column;need(v.allFinite(),"DIRECTION_NONFINITE");
        double reduced=p.b[row];for(int k=0;k<n;++k) {reduced-=p.b[basis[k]]*v[k];}need(std::isfinite(reduced),"COST_NONFINITE");
        const double orientation=reduced>=0.?1.:-1.;double step=orientation>0.?weights[row]:std::numeric_limits<double>::infinity();int leave=orientation>0.?row:-1,leaving_basis=-1;
        for(int k=0;k<n;++k) {const double direction=orientation*v[k];if(direction>=0.) {continue;}const double candidate=weights[basis[k]]/(-direction);
          if(candidate<step||(candidate==step&&(leave<0||basis[k]<leave))) {step=candidate;leave=basis[k];leaving_basis=k;}}
        need(std::isfinite(step)&&step>=0.&&leave>=0,"NO_FINITE_STEP");if(step>0.) {step=std::nextafter(step,0.);}if(step==0.) {++out.zero_steps;}
        for(int k=0;k<n;++k) {weights[basis[k]]+=step*(orientation*v[k]);need(std::isfinite(weights[basis[k]])&&weights[basis[k]]>=0.,"NEGATIVE_OR_NONFINITE_UPDATE");}
        weights[row]-=orientation*step;need(std::isfinite(weights[row])&&weights[row]>=0.,"NEGATIVE_OR_NONFINITE_UPDATE");
        // 仅原最小比值的离开行置零；没有截负。舍入剩余引入的误差由下方完整残差认证承担。
        out.erased_weight_max=std::max(out.erased_weight_max,weights[leave]);weights[leave]=0.;
        if(leaving_basis>=0) {basic[leave]=false;basic[row]=true;basis[leaving_basis]=row;++out.pivots;refresh();}
      }
    }
    for(int row=0;row<m;++row) {if(weights[row]>0.) {out.rows.push_back(row);out.weights.push_back(weights[row]);}}
    need(out.rows.size()<=static_cast<std::size_t>(p.columns),"NOT_SPARSE");I rhs;for(double x:q) {out.residual.emplace_back(x);}
    for(std::size_t k=0;k<out.rows.size();++k) {within(deadline);const int row=out.rows[k];const I w(out.weights[k]);rhs=rhs+w*I(p.b[row]);
      for(int j=0;j<n;++j) {out.residual[j]=out.residual[j]-w*I(p.a[row*n+j]);}}
    I bound=rhs;for(auto r:out.residual) {bound=bound+I(r.magnitude());}out.upper=bound.hi;within(deadline);out.valid=true;
    out.tight=(I(out.upper)-I(native_bound)).hi<=1e-10;out.reason=out.tight?"SPARSE_NONNEGATIVE_CERTIFICATE":"SPARSE_BUT_NOT_TIGHT";
  }catch(const std::exception & e) {out.valid=false;out.tight=false;out.reason=e.what();}
  out.total_s=std::chrono::duration<double>(Clock::now()-start).count();return out;
}
}
