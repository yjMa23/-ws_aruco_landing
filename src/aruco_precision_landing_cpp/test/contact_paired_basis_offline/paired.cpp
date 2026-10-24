// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "paired.hpp"
#include <cfenv>
#include <map>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::paired_basis_offline
{
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::runtime_error(why);}}
void within(d::Clock::time_point end) {need(d::Clock::now()<end,"DEADLINE");}
void environment() {need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0,"ROUNDING_ENVIRONMENT");}
double a(const d::Problem & p,int row,int k)
{const int m=p.b.size();return row<m?p.a[row*p.columns+k]:((row-m)/2==k?((row-m)%2?-1.:1.):0.);}
double b(const d::Problem & p,int row) {return row<static_cast<int>(p.b.size())?p.b[row]:1.;}
}
Basis::Basis(const d::Model & model,d::Clock::time_point end):model_(model)
{
  const auto start=d::Clock::now();within(end);square_root_joint_support_offline::validate_problem(model.problem);need(model.id>=0&&model.axis>=0&&model.axis<6,"MODEL_IDENTITY");
  try {
    const auto & p=model.problem;const int n=p.columns,m=p.b.size();std::map<std::vector<double>,int> tight;
    for(int row=0;row<m+2*n;++row) {within(end);std::vector<double> key(n);for(int k=0;k<n;++k) {key[k]=a(p,row,k);}
      auto it=tight.find(key);if(it==tight.end()||b(p,row)<b(p,it->second)) {tight[key]=row;}}
    std::vector<std::array<int,2>> pairs;std::vector<double> scales;
    for(const auto & item:tight) {within(end);const auto first=std::find_if(item.first.begin(),item.first.end(),[](double v){return v!=0.;});if(first==item.first.end()||*first<0.) {continue;}
      auto opposite=item.first;for(auto & v:opposite) {v=-v;}const auto it=tight.find(opposite);if(it==tight.end()) {continue;}
      const double scale=b(p,item.second)/2.+b(p,it->second)/2.;need(std::isfinite(scale)&&scale>0.,"PAIR_SCALE");pairs.push_back({item.second,it->second});scales.push_back(scale);
    }
    need(pairs.size()>=static_cast<std::size_t>(n),"PAIR_RANK");Eigen::MatrixXd all(n,pairs.size());
    for(std::size_t j=0;j<pairs.size();++j) {for(int k=0;k<n;++k) {all(k,j)=a(p,pairs[j][0],k)/scales[j];}}
    need(all.allFinite(),"PAIR_MATRIX_NONFINITE");const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(all);need(qr.rank()==n,"PAIR_RANK");Eigen::MatrixXd selected(n,n);
    for(int j=0;j<n;++j) {const int id=qr.colsPermutation().indices()[j];prepared_.pairs.push_back(pairs[id]);prepared_.scale.push_back(scales[id]);selected.col(j)=all.col(id);}
    factor_.compute(selected);need(factor_.rank()==n,"SELECTED_RANK");within(end);prepared_.ready=true;prepared_.reason="PAIRED_FULL_RANK_BASIS";
  }catch(const std::exception & e) {within(end);prepared_.ready=false;prepared_.reason=e.what();prepared_.pairs.clear();prepared_.scale.clear();}
  prepared_.total_s=std::chrono::duration<double>(d::Clock::now()-start).count();
}
Result Basis::support(const d::Query & query,d::Clock::time_point end) const
{
  const auto start=d::Clock::now();Result out;
  try {
    within(end);environment();const auto & p=model_.problem;const int n=p.columns;need(query.revision==model_.revision&&query.q.size()==static_cast<std::size_t>(n),"CURRENT_Q_VERSION");
    need(std::all_of(query.q.begin(),query.q.end(),[](double v){return std::isfinite(v);}),"NONFINITE_Q");out.unitbox=!prepared_.ready;
    if(prepared_.ready) {const Eigen::Map<const Eigen::VectorXd> q(query.q.data(),n);const auto w=factor_.solve(q).eval();need(w.allFinite(),"COEFFICIENT_NONFINITE");out.signed_coefficients.assign(w.data(),w.data()+w.size());std::map<int,double> weights;
      for(int k=0;k<n;++k) {const double value=w[k]/prepared_.scale[k];need(std::isfinite(value),"MAPPED_COEFFICIENT_NONFINITE");
        // 负系数选择精确反向原行，完整保留其绝对值；这里没有截负dual。
        if(value!=0.) {weights[prepared_.pairs[k][value<0.?1:0]]+=std::abs(value);}}
      for(const auto & item:weights) {out.rows.push_back(item.first);out.weights.push_back(item.second);}
    }
    I sum=query.constant;for(double value:query.q) {out.residual.emplace_back(value);}
    for(std::size_t j=0;j<out.rows.size();++j) {within(end);const I weight(out.weights[j]);sum=sum+weight*I(b(p,out.rows[j]));
      for(int k=0;k<n;++k) {out.residual[k]=out.residual[k]-weight*I(a(p,out.rows[j],k));}}
    for(auto r:out.residual) {sum=sum+I(r.magnitude());}out.upper=sum.hi;within(end);out.valid=true;out.reason=out.unitbox?"UNITBOX_PREPARATION_FALLBACK":"NONNEGATIVE_PAIRED_DIRECTION";
  }catch(const std::exception & e) {out.valid=false;out.reason=e.what();}
  out.total_s=std::chrono::duration<double>(d::Clock::now()-start).count();return out;
}
}
