// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "bernstein_support.hpp"
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace aruco_precision_landing_cpp::bernstein_support_offline
{
namespace
{
using I=Interval;
void rounding()
{if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}}
bool valid(I x) {return std::isfinite(x.lo) && std::isfinite(x.hi) && x.lo<=x.hi;}
bool finite(const std::vector<double> & values)
{return std::all_of(values.begin(),values.end(),[](double x) {return std::isfinite(x);});}
void coefficients(const std::vector<I> & values)
{
  if(values.empty() || values.size()>8 || !std::all_of(values.begin(),values.end(),valid))
  {throw std::invalid_argument("invalid polynomial coefficients");}
}
I power(I x,int exponent)
{I out(1.);for(int k=0;k<exponent;++k) {out=out*x;}return out;}
int choose(int n,int k)
{int out=1;for(int j=1;j<=k;++j) {out=out*(n-j+1)/j;}return out;}
std::pair<std::vector<I>,std::vector<I>> split(std::vector<I> work,I z)
{
  const int n=work.size()-1;std::vector<I> left(n+1),right(n+1);
  left[0]=work[0];right[n]=work[n];
  for(int level=1;level<=n;++level) {
    for(int k=0;k<=n-level;++k) {work[k]=(I(1.)-z)*work[k]+z*work[k+1];}
    left[level]=work[0];right[n-level]=work[n-level];
  }return {left,right};
}
I hull(const std::vector<I> & values)
{
  double lo=values.front().lo,hi=values.front().hi;
  for(I x:values) {lo=std::min(lo,x.lo);hi=std::max(hi,x.hi);}return I(lo,hi);
}
}
std::vector<Certificate> support_controls(const native_support_offline::Problem & p,
  const std::vector<double> & transform,const Controls & q,const std::vector<I> & additive)
{
  rounding();const int n=p.columns;const auto m=p.b.size();
  if(n<1 || n>7 || m>7 || p.a.size()!=m*n || transform.size()!=m*n ||
    !finite(p.a) || !finite(p.b) || !finite(transform) || q.empty() || q.size()>8 ||
    additive.size()!=q.size() || !std::all_of(additive.begin(),additive.end(),valid))
  {throw std::invalid_argument("invalid Bernstein support input");}
  for(const auto & row:q) {
    if(row.size()!=static_cast<std::size_t>(n) || !std::all_of(row.begin(),row.end(),valid))
    {throw std::invalid_argument("invalid objective controls");}
  }
  const native_support_offline::Problem box{n,{},{}};std::vector<Certificate> result;result.reserve(q.size());
  for(std::size_t k=0;k<q.size();++k) {
    Certificate value;I pad;value.q_mid.reserve(n);value.weights.resize(m);
    for(I x:q[k]) {const double middle=x.midpoint();value.q_mid.push_back(middle);pad=pad+I((x-I(middle)).magnitude());}
    for(std::size_t i=0;i<m;++i) {
      double raw=0.;for(int j=0;j<n;++j) {raw+=transform[i*n+j]*value.q_mid[j];}
      if(!std::isfinite(raw)) {throw std::runtime_error("nonfinite multiplier candidate");}
      value.weights[i]=std::max(0.,raw);
    }
    value.support_bound=native_support_offline::certify(p,value.weights,value.q_mid,false);
    const double box_bound=native_support_offline::certify(box,{},value.q_mid,false);
    // 数值基只产生候选；病态/任意M仍可回到原unitbox证书，不排除该叶。
    if(m==0 || box_bound<value.support_bound) {
      value.unitbox=true;value.support_bound=box_bound;std::fill(value.weights.begin(),value.weights.end(),0.);
    }
    value.objective_pad=pad.hi;
    value.upper=(I(value.support_bound)+I(value.objective_pad)+additive[k]).hi;
    result.push_back(std::move(value));
  }return result;
}
std::vector<Interval> bernstein_controls(const std::vector<I> & c,double left,double right)
{
  rounding();coefficients(c);
  if(!std::isfinite(left) || !std::isfinite(right) || left>right) {throw std::invalid_argument("invalid polynomial domain");}
  const int n=c.size()-1;const I step=I(right)-I(left);std::vector<I> shifted(n+1),result(n+1);
  for(int j=0;j<=n;++j) {
    for(int k=j;k<=n;++k) {shifted[j]=shifted[j]+c[k]*I(choose(k,j))*power(I(left),k-j)*power(step,j);}
  }
  for(int i=0;i<=n;++i) {
    for(int j=0;j<=i;++j) {result[i]=result[i]+shifted[j]*I(choose(i,j))/I(choose(n,j));}
  }return result;
}
Interval bernstein_range(const std::vector<I> & controls,I z)
{
  rounding();coefficients(controls);
  if(!valid(z) || z.lo<0. || z.hi>1.) {throw std::invalid_argument("invalid normalized subinterval");}
  if(z.lo==0. && z.hi==1.) {return hull(controls);}
  if(z.lo==z.hi) {
    if(z.lo==0.) {return controls.front();}if(z.lo==1.) {return controls.back();}
    return split(controls,I(z.lo)).first.back();
  }
  // 先得[0,b]的控制点，再按精确a/b取[a,b]；比值和所有系数保留向外区间。
  const auto left=split(controls,I(z.hi)).first;
  return hull(split(left,I(z.lo)/I(z.hi)).second);
}
}
