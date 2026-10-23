// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "kernel.hpp"
#include <algorithm>
#include <cfenv>
#include <chrono>
#include <set>
#include <stdexcept>
#include <xmmintrin.h>

namespace aruco_precision_landing_cpp::correlated_union_offline
{
namespace
{
using Clock=std::chrono::steady_clock;
void need(bool ok) {if(!ok) {throw std::runtime_error("CORRELATED_SUPPORT_INVALID");}}
void finite(const std::vector<double> & a) {for(double v:a) {need(std::isfinite(v));}}
struct Projection {Interval rhs;std::vector<Interval> columns;};
Projection project(const Model & m,const Pool & pool)
{
  const auto & p=m.problem;const int n=p.columns;Projection out;out.columns.resize(n);
  // 仅零权重行跳过；任意原完整行/盒仍由非负不等式和原盒残差覆盖。
  for(auto w:pool.weights) {
    const int row=w.row;out.rhs=out.rhs+Interval(w.value)*Interval(row<static_cast<int>(p.b.size())?p.b[row]:1.);
    for(int k=0;k<n;++k) {const double a=row<static_cast<int>(p.b.size())?p.a[row*n+k]:
        ((row-static_cast<int>(p.b.size()))/2==k?((row-static_cast<int>(p.b.size()))%2?-1.:1.):0.);
      out.columns[k]=out.columns[k]+Interval(w.value)*Interval(a);}}
  return out;
}
Proof certify(const Query & q,const Projection & p,int pool)
{
  Proof out;out.leaf=q.leaf;out.pool=pool;Interval value=p.rhs+q.constant;
  for(std::size_t k=0;k<q.q.size();++k) {auto residual=Interval(q.q[k])-p.columns[k];out.residual.push_back(residual);value=value+Interval(residual.magnitude());}
  out.upper=value.hi;return out;
}
}
void Frame::synchronize(std::uint64_t generation,double observed,double now,double deadline,const std::vector<Model> & models)
{
  valid_=false;need(generation>generation_);generation_=generation;models_.clear();
  need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);
  need(std::isfinite(observed)&&std::isfinite(now)&&std::isfinite(deadline)&&observed>observed_&&now>=last_&&observed<=now&&now-observed<=.05&&now<=deadline);
  observed_=observed;last_=now;deadline_=deadline;need(!models.empty()&&models.size()<=4096);std::set<int> ids;
  for(const auto & m:models) {const auto & p=m.problem;need(m.id>=0&&m.axis>=0&&m.axis<6&&ids.insert(m.id).second&&
      (p.columns==2||p.columns==7)&&p.b.size()<=2048&&p.a.size()==p.b.size()*p.columns);finite(p.a);finite(p.b);}
  models_=models;valid_=true;
}
Result Frame::solve(const std::vector<Query> & queries,const std::function<Oracle(int)> & oracle,double now)
{
  const auto start=Clock::now();
  try {
    need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);
    need(valid_&&std::isfinite(now)&&now>=last_&&now-observed_<=.05&&now<=deadline_);last_=now;need(!queries.empty());
    std::set<int> seen;for(const auto & q:queries) {need(q.leaf>=0&&q.leaf<static_cast<int>(models_.size())&&seen.insert(q.leaf).second);
      const auto & m=models_[q.leaf];need(q.revision==m.revision&&q.q.size()==static_cast<std::size_t>(m.problem.columns));finite(q.q);}
    const auto & first=models_[queries.front().leaf];std::vector<Query> sorted=queries;
    std::sort(sorted.begin(),sorted.end(),[&](const Query & a,const Query & b){return models_[a.leaf].id<models_[b.leaf].id;});
    for(std::size_t i=0;i<models_.size();++i) {const auto & m=models_[i];if(m.axis==first.axis) {need(seen.count(static_cast<int>(i))==1);}}
    for(const auto & q:queries) {const auto & m=models_[q.leaf];need(m.axis==first.axis&&m.problem.columns==first.problem.columns&&m.problem.b.size()==first.problem.b.size());}
    Result out;out.lower=-std::numeric_limits<double>::infinity();const int size=first.problem.b.size()+2*first.problem.columns;
    std::vector<bool> visited(sorted.size(),false);std::vector<Proof> current(sorted.size());
    auto add=[&](Pool pool) {
        const int id=out.pools.size();for(auto w:pool.weights) {need(w.row>=0&&w.row<size&&std::isfinite(w.value)&&w.value>0.);}
        for(std::size_t j=0;j<sorted.size();++j) {auto proof=certify(sorted[j],project(models_[sorted[j].leaf],pool),id);
          if(id==0||proof.upper<current[j].upper) {current[j]=std::move(proof);}}
        out.pools.push_back(std::move(pool));return id;
      };
    add({-1,{}});if(first.problem.b.size()>=2) {add({-2,{{static_cast<int>(first.problem.b.size())-2,1.}}});add({-3,{{static_cast<int>(first.problem.b.size())-1,1.}}});}
    auto visit=[&](std::size_t index) {
        need(!visited[index]);const auto & q=sorted[index];const double before=current[index].upper;const auto data=oracle(q.leaf);
        need(data.weights.size()==static_cast<std::size_t>(size));finite(data.weights);Pool pool;pool.source=q.leaf;
        for(int k=0;k<size;++k) {need(data.weights[k]>=0.);if(data.weights[k]>0.) {pool.weights.push_back({k,data.weights[k]});}}
        const int id=add(std::move(pool));need(data.lower.lo<=current[index].upper);
        visited[index]=true;out.lower=std::max(out.lower,data.lower.lo);out.visits.push_back({q.leaf,id,before,data.lower.lo});
      };
    visit(0);
    while(true) {
      std::size_t top=0;for(std::size_t i=1;i<current.size();++i) {if(current[i].upper>current[top].upper) {top=i;}}
      out.upper=current[top].upper;out.tight=out.upper-out.lower<=1e-7*std::max(1.,std::abs(out.lower));
      if(out.tight||visited[top]) {break;}visit(top);
    }
    out.proofs=std::move(current);out.math_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();if(!out.tight) {valid_=false;}return out;
  } catch(...) {valid_=false;throw;}
}
}
