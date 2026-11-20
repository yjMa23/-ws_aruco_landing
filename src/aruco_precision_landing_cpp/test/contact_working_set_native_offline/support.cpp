// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "support.hpp"
#include "../contact_square_root_joint_support_offline/witness.hpp"
#include <algorithm>
#include <numeric>
#include <stdexcept>
namespace aruco_precision_landing_cpp::working_set_native_offline
{
namespace
{
void need(bool ok,const char * reason) {if(!ok) {throw std::runtime_error(reason);}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}
Problem subset(const Problem & p,const std::vector<int> & ids)
{
  Problem small;small.columns=p.columns;small.b.reserve(ids.size());small.a.reserve(ids.size()*p.columns);
  for(int i:ids) {small.b.push_back(p.b.at(i));small.a.insert(small.a.end(),p.a.begin()+i*p.columns,p.a.begin()+(i+1)*p.columns);}return small;
}
void candidate(Result & out,const std::vector<int> & ids,const std::vector<double> & values,double upper)
{
  need(ids.size()==values.size()&&std::isfinite(upper),"CERTIFICATE_SHAPE_FINITE");if(upper>=out.upper) {return;}
  out.upper=upper;out.rows.clear();out.weights.clear();
  for(std::size_t k=0;k<ids.size();++k) {need(values[k]>=0.&&std::isfinite(values[k]),"NEGATIVE_OR_NONFINITE_MASS");if(values[k]>0.) {out.rows.push_back(ids[k]);out.weights.push_back(values[k]);}}
}
}
Session::Session(const Problem & p,std::uint64_t revision,std::uint64_t generation,double observed)
:problem_(p),revision_(revision),generation_(generation),observed_(observed),last_(observed)
{
  square_root_joint_support_offline::validate_problem(problem_);need(generation>0&&std::isfinite(observed),"CONTEXT_GENERATION_CLOCK");
}
Result Session::support(const std::vector<double> & q,std::uint64_t revision,std::uint64_t generation,double now,Clock::time_point deadline)
{
  const auto begin=Clock::now();Result out;
  try {
    need(healthy_,"LATCHED_INVALID");within(deadline);square_root_joint_support_offline::validate_problem(problem_);
    need(revision==revision_&&generation==generation_&&std::isfinite(now)&&now>=last_&&now>=observed_&&now-observed_<=.05,"CONTEXT_VERSION_CLOCK");last_=now;
    const auto & p=problem_;const int n=p.columns,m=p.b.size();need(q.size()==static_cast<std::size_t>(n)&&std::all_of(q.begin(),q.end(),[](double x){return std::isfinite(x);}),"DIRECTION_SHAPE_FINITE");
    I box;for(double x:q) {box=box+I(std::abs(x));}out.upper=box.hi;
    auto scan=[&](const std::vector<double> & x,double tolerance,double & maximum) {
        within(deadline);need(x.size()==static_cast<std::size_t>(n),"PRIMAL_DIMENSION");++out.full_scans;maximum=0.;std::vector<bool> selected(m,false);for(int i:selected_) {selected[i]=true;}std::vector<std::pair<double,int>> violated;
        for(int j=0;j<n;++j) {out.scan_row_tests+=2;need(std::isfinite(x[j]),"NONFINITE_PRIMAL");maximum=std::max(maximum,std::abs(x[j])-1.);}
        for(int i=0;i<m;++i) {if(i%32==0) {within(deadline);}++out.scan_row_tests;double v=-p.b[i];for(int j=0;j<n;++j) {v+=p.a[i*n+j]*x[j];}need(std::isfinite(v),"NONFINITE_FULL_P_SCAN");maximum=std::max(maximum,v);if(!selected[i]&&v>tolerance) {violated.emplace_back(v,i);}}
        std::sort(violated.begin(),violated.end(),[](const auto & a,const auto & b){return a.first!=b.first?a.first>b.first:a.second<b.second;});std::vector<int> added;
        for(std::size_t k=0;k<std::min(violated.size(),static_cast<std::size_t>(n));++k) {added.push_back(violated[k].second);}return added;
      };
    if(selected_.empty()) {std::vector<double> x;for(double v:q) {x.push_back(v>0.?1.:v<0.?-1.:0.);}double maximum;selected_=scan(x,0.,maximum);}
    bool closed=false;
    for(int attempt=0;attempt<9;++attempt) {
      within(deadline);Step step;step.full_fallback=attempt==8;
      if(step.full_fallback) {step.rows.resize(m);std::iota(step.rows.begin(),step.rows.end(),0);out.used_full_fallback=true;}else {step.rows=selected_;}
      const auto small=subset(p,step.rows);step.raw=native_support_offline::solve(small,q,false);out.steps.push_back(std::move(step));auto & actual=out.steps.back();within(deadline);
      need(actual.raw.valid&&actual.raw.status==0,"ORIGINAL_NATIVE_FAILURE");need(actual.raw.dual.size()==actual.rows.size()&&std::all_of(actual.raw.dual.begin(),actual.raw.dual.end(),[](double x){return std::isfinite(x)&&x>=0.;}),"NEGATIVE_OR_NONFINITE_NATIVE_DUAL");
      candidate(out,actual.rows,actual.raw.dual,actual.raw.certified_bound);actual.added=scan(actual.raw.primal,1e-9,actual.scan_max);++out.numeric_checks;actual.full_numeric=square_root_joint_support_offline::numeric_point(p,actual.raw.primal);
      if(actual.full_numeric) {closed=true;out.primal=actual.raw.primal;
        out.purification=positive_dual_offline::purify(small,q,actual.raw.dual,actual.raw.certified_bound,deadline);
        if(out.purification.valid) {std::vector<int> mapped;for(int i:out.purification.rows) {mapped.push_back(actual.rows.at(i));}candidate(out,mapped,out.purification.weights,out.purification.upper);}break;
      }
      need(!actual.full_fallback&&!actual.added.empty(),"FULL_NUMERIC_POINT_REJECTED");selected_.insert(selected_.end(),actual.added.begin(),actual.added.end());
    }
    need(closed,"FINITE_BUDGET_NOT_CLOSED");
    // 最终证明只引用完整P原索引；未选约束从未从物理P删除，残差仍由原unitbox补偿。
    for(double x:q) {out.residual.emplace_back(x);}
    for(std::size_t k=0;k<out.rows.size();++k) {for(int j=0;j<n;++j) {out.residual[j]=out.residual[j]-I(out.weights[k])*I(p.a[out.rows[k]*n+j]);}}
    within(deadline);out.valid=true;out.reason="CERTIFIED_FULL_P_NUMERIC_NOT_STRICT";
  }catch(const std::exception & e) {healthy_=false;out.valid=false;out.reason=e.what();}
  out.total_s=std::chrono::duration<double>(Clock::now()-begin).count();return out;
}
}
