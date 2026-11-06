// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "witness.hpp"
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::square_root_joint_support_offline
{
namespace
{
using I=Interval;
void within(Clock::time_point deadline) {if(Clock::now()>=deadline) {throw std::runtime_error("DEADLINE");}}
bool finite(const std::vector<double> & x) {return std::all_of(x.begin(),x.end(),[](double v) {return std::isfinite(v);});}
I dot(const std::vector<double> & a,const std::vector<double> & b)
{I out(0.);for(std::size_t j=0;j<a.size();++j) {out=out+I(a[j])*I(b[j]);}return out;}
/**
 * @brief 对同一原行残差取两种向外外包的交集，避免近边界中心放大逐项舍入保守量。
 * @param p/r 原系数多面体及行号。@param x 已检查的有限原系数点。
 * @return 原区间与从-b开始的FMA区间交集；FMA非有限时保留原区间。
 * @throws runtime_error 原区间非有限或交集为空；不修改点、门限或舍入模式。
 */
I row_residual(const Problem & p,std::size_t r,const std::vector<double> & x)
{
  I original(0.);for(int j=0;j<p.columns;++j) {original=original+I(p.a[r*p.columns+j])*I(x[j]);}
  original=original-I(p.b[r]);I fused(-p.b[r]);
  for(int j=0;j<p.columns;++j) {
    const double a=p.a[r*p.columns+j];
    const double lo=joint_strip_offline::down(std::fma(a,x[j],fused.lo)),hi=joint_strip_offline::up(std::fma(a,x[j],fused.hi));
    if(!std::isfinite(lo)||!std::isfinite(hi)) {return original;}
    fused=I(lo,hi);
  }
  return I(std::max(original.lo,fused.lo),std::min(original.hi,fused.hi));
}
std::vector<I> residuals(const Problem & p,const std::vector<double> & x,Clock::time_point deadline)
{
  std::vector<I> out;out.reserve(p.b.size()+2*p.columns);
  for(std::size_t r=0;r<p.b.size();++r) {
    if(r%32==0) {within(deadline);}out.push_back(row_residual(p,r,x));
  }
  for(double value:x) {out.push_back(I(value)-I(1.));out.push_back(-I(value)-I(1.));}return out;
}
}
void validate_problem(const Problem & p)
{
  if((p.columns!=2 && p.columns!=7) || p.b.size()>2048 || p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) || !finite(p.a) || !finite(p.b))
  {throw std::invalid_argument("INVALID_PROBLEM");}
  if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("ROUNDING_ENVIRONMENT");}
}
bool numeric_point(const Problem & p,const std::vector<double> & x)
{
  if((p.columns!=2 && p.columns!=7) || p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) || p.b.size()>2048) {return false;}
  if(x.size()!=static_cast<std::size_t>(p.columns) || !finite(x)) {return false;}
  for(double v:x) {if(std::abs(v)>1.+1e-9) {return false;}}
  for(std::size_t r=0;r<p.b.size();++r) {
    double v=-p.b[r];for(int j=0;j<p.columns;++j) {v+=p.a[r*p.columns+j]*x[j];}
    if(!std::isfinite(v) || v>1e-9) {return false;}
  }return true;
}
bool strict_point(const Problem & p,const std::vector<double> & x,Clock::time_point deadline)
{
  within(deadline);
  if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("ROUNDING_ENVIRONMENT");}
  if((p.columns!=2 && p.columns!=7) || p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) || p.b.size()>2048) {return false;}
  if(x.size()!=static_cast<std::size_t>(p.columns) || !finite(x)) {return false;}
  for(double v:x) {if(std::abs(v)>1.) {return false;}}
  for(std::size_t r=0;r<p.b.size();++r) {
    if(r%32==0) {within(deadline);}I value(0.);for(int j=0;j<p.columns;++j) {value=value+I(p.a[r*p.columns+j])*I(x[j]);}
    if((value-I(p.b[r])).hi>0.) {return false;}
  }return true;
}
WitnessBank::WitnessBank(const Problem & p):problem_(p) {validate_problem(p);}
bool WitnessBank::offer(const std::vector<double> & x,Clock::time_point deadline)
{
  within(deadline);validate_problem(problem_);if(!strict_point(problem_,x,deadline)) {return false;}
  if(std::find(points_.begin(),points_.end(),x)!=points_.end()) {return true;}
  if(points_.size()>=21) {throw std::runtime_error("WITNESS_CAPACITY");}points_.push_back(x);
  std::vector<double> mean(problem_.columns,0.);for(const auto & p:points_) {for(int j=0;j<problem_.columns;++j) {mean[j]+=p[j]/points_.size();}}
  if(center_.empty() || strict_point(problem_,mean,deadline)) {
    center_=center_.empty()?x:mean;slack_=residuals(problem_,center_,deadline);for(auto & s:slack_) {s=-s;}
  }within(deadline);return true;
}
LowerWitness WitnessBank::bound(const std::vector<double> & q,const std::vector<double> & raw,Clock::time_point deadline) const
{
  within(deadline);validate_problem(problem_);if(q.size()!=static_cast<std::size_t>(problem_.columns) || !finite(q)) {throw std::invalid_argument("INVALID_DIRECTION");}
  LowerWitness best;best.numeric_gate=numeric_point(problem_,raw);if(!best.numeric_gate || center_.empty()) {return best;}
  auto point=[&](const std::vector<double> & x) {
      const I lower=dot(q,x);if(!best.valid || lower.lo>best.value.lo) {best.valid=true;best.kind="POINT";best.point=x;best.center.clear();best.tau=0.;best.value=lower;}
    };
  for(const auto & x:points_) {point(x);}point(center_);
  const auto r=residuals(problem_,raw,deadline);double tau=0.;
  for(std::size_t i=0;i<r.size();++i) {
    if(r[i].hi<=0.) {continue;}if(slack_[i].lo<=0.) {tau=1.;break;}
    // 向外上端给出每行充分混合比例，统一最大值证明同一个精确实数点可行。
    tau=std::max(tau,std::min(1.,(I(r[i].hi)/(I(r[i].hi)+I(slack_[i].lo))).hi));
  }
  if(tau==0.) {point(raw);}else if(tau<1.) {
    const I lower=(I(1.)-I(tau))*dot(q,raw)+I(tau)*dot(q,center_);
    if(lower.lo>best.value.lo) {best.kind="MIX";best.point=raw;best.center=center_;best.tau=tau;best.value=lower;}
  }
  within(deadline);return best;
}
}
