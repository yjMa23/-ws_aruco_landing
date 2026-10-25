// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "rowsets.hpp"
#include "../contact_row_cone_offline/completion.hpp"
#include <array>
#include <cfenv>
#include <set>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::owned_rowset_endpoint_offline
{
namespace
{
using I=row_cone_offline::Interval;
void need(bool value) {if(!value) {throw std::runtime_error("OWNED_ROWSET_INVALID");}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline);}
double coefficient(const Problem & p,int row,int k)
{const int m=p.b.size();return row<m?p.a[row*p.columns+k]:((row-m)/2==k?((row-m)%2?-1.:1.):0.);}
double rhs(const Problem & p,int row) {return row<static_cast<int>(p.b.size())?p.b[row]:1.;}
double score(const Problem & p,const Query & q,const std::vector<int> & rows,const std::vector<double> & weights)
{
  double v=q.constant.midpoint();std::array<double,7> residual;std::copy(q.q.begin(),q.q.end(),residual.begin());
  for(std::size_t j=0;j<rows.size();++j) {v+=weights[j]*rhs(p,rows[j]);for(int k=0;k<p.columns;++k) {residual[k]-=weights[j]*coefficient(p,rows[j],k);}}
  for(int k=0;k<p.columns;++k) {v+=std::abs(residual[k]);}return v;
}
Proof certify(const Problem & p,const Query & q,int family,const std::vector<int> & rows,const std::vector<double> & weights)
{
  Proof out;out.leaf=0;out.family=family;out.rows=rows;out.weights=weights;I value=q.constant;
  for(double x:q.q) {out.residual.emplace_back(x);}
  for(std::size_t j=0;j<rows.size();++j) {need(weights[j]>=0.&&std::isfinite(weights[j]));if(weights[j]==0.) {continue;}
    value=value+I(weights[j])*I(rhs(p,rows[j]));for(int k=0;k<p.columns;++k) {out.residual[k]=out.residual[k]-I(weights[j])*I(coefficient(p,rows[j],k));}}
  for(auto r:out.residual) {value=value+I(r.magnitude());}out.upper=value.hi;return out;
}
struct Factor {int original;std::vector<int> ids;Eigen::MatrixXd q,r;bool usable{},reverse_ready{};std::vector<std::vector<int>> reverse;};
}
Result evaluate(const row_cone_offline::Model & model,const std::vector<std::vector<int>> & rowsets,
  const std::vector<Query> & queries,std::uint64_t generation,double observed,double now,double valid_until,Clock::time_point deadline)
{
  within(deadline);need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);
  need(generation>0&&std::isfinite(observed)&&std::isfinite(now)&&std::isfinite(valid_until)&&observed<=now&&now-observed<=.05&&valid_until>=now);
  const auto & p=model.problem;const int n=p.columns,m=p.b.size();need(model.id>=0&&model.axis>=0&&model.axis<6&&(n==2||n==7)&&m>0&&m<=2048&&p.a.size()==static_cast<std::size_t>(m*n));
  for(double x:p.a) {need(std::isfinite(x));}for(double x:p.b) {need(std::isfinite(x));}
  need(rowsets.size()==static_cast<std::size_t>(n==7?4:6)&&queries.size()==4);
  for(const auto & q:queries) {need(q.leaf==0&&q.revision==model.revision&&q.q.size()==static_cast<std::size_t>(n)&&std::isfinite(q.constant.lo)&&std::isfinite(q.constant.hi)&&q.constant.lo<=q.constant.hi);for(double x:q.q) {need(std::isfinite(x));}}
  Result out;std::vector<Factor> factors;std::set<std::vector<int>> seen;
  for(std::size_t index=0;index<rowsets.size();++index) {
    within(deadline);const auto & ids=rowsets[index];need(ids.size()<=static_cast<std::size_t>(n));std::set<int> unique;
    for(int row:ids) {need(row>=0&&row<m+2*n&&unique.insert(row).second);}if(ids.empty()||!seen.insert(ids).second) {continue;}
    const int k=ids.size();Eigen::MatrixXd matrix(n,k);for(int j=0;j<k;++j) {for(int a=0;a<n;++a) {matrix(a,j)=coefficient(p,ids[j],a);}}
    Eigen::HouseholderQR<Eigen::MatrixXd> qr(matrix);Factor f;f.original=index;f.ids=ids;f.r=qr.matrixQR().topLeftCorner(k,k).template triangularView<Eigen::Upper>();f.q=qr.householderQ()*Eigen::MatrixXd::Identity(n,k);f.usable=f.q.allFinite()&&f.r.allFinite();
    for(int j=0;j<k;++j) {f.usable=f.usable&&f.r(j,j)!=0.;}factors.push_back(std::move(f));++out.factorizations;
  }
  for(const auto & query:queries) {
    within(deadline);auto box=certify(p,query,-1,{},{});++out.certifications;double best=score(p,query,{},{});std::vector<int> rows;std::vector<double> weights,signed_weights;int chosen=-1;
    for(auto & f:factors) {
      within(deadline);++out.trials;if(!f.usable) {++out.rejected;continue;}
      Eigen::Map<const Eigen::VectorXd> direction(query.q.data(),n);const Eigen::VectorXd lambda=f.r.triangularView<Eigen::Upper>().solve(f.q.transpose()*direction);
      if(!lambda.allFinite()) {++out.rejected;continue;}std::vector<double> values(lambda.data(),lambda.data()+lambda.size());const std::vector<int> * ids=&f.ids;const std::vector<double> * mass=&values;row_cone_offline::Expansion expansion;
      if(lambda.minCoeff()<0.) {
        if(!f.reverse_ready) {for(int row:f.ids) {within(deadline);f.reverse.push_back(row_cone_offline::opposite_rows(p,row));}f.reverse_ready=true;++out.reverse_preparations;}
        expansion=row_cone_offline::expand_rows(f.ids,values,f.reverse);if(!expansion.valid) {++out.rejected;continue;}ids=&expansion.rows;mass=&expansion.weights;
      }
      const double value=score(p,query,*ids,*mass);if(!std::isfinite(value)) {++out.rejected;continue;}
      if(value<best) {best=value;chosen=f.original;rows=*ids;weights=*mass;signed_weights=values;}
    }
    // 数值赢家只决定付一次最终认证；证书不优于初始单位盒时仍返回后者。
    if(chosen>=0) {auto proof=certify(p,query,chosen,rows,weights);++out.certifications;proof.signed_weights=std::move(signed_weights);if(proof.upper<box.upper) {box=std::move(proof);}}
    out.proofs.push_back(std::move(box));
  }
  within(deadline);return out;
}
}
