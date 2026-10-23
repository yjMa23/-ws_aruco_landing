// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "rows.hpp"
#include <algorithm>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::equivalent_rows_offline
{
namespace
{
using Clock=std::chrono::steady_clock;

void validate(const n::Problem & p,double scale0)
{
  if((p.columns!=2 && p.columns!=7) || p.b.size()>2062 ||
    p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) ||
    !std::isfinite(scale0) || scale0<=0. ||
    !std::all_of(p.a.begin(),p.a.end(),[](double x) {return std::isfinite(x);}) ||
    !std::all_of(p.b.begin(),p.b.end(),[](double x) {return std::isfinite(x);}))
  {throw std::invalid_argument("invalid complete equivalent-row input");}
  if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("equivalent rows require nearest rounding");}
}

/** @brief 只尝试给定原末三行；权重失败无证明，区间失败保留已完成前缀。
 * @param p 原完整矩阵；j/i/k及sj/si/sk来自同一符号栈和共同正行键。
 * @return 固定运算树的实际证据，不更换权重或调用求解器；分配异常上抛。
 */
Attempt attempt(const n::Problem & p,int sign,int j,int i,int k,
  double sj,double si,double sk)
{
  Attempt out;out.sign=sign;out.j=j;out.i=i;out.k=k;
  const double numerator=sk-si,denominator=sk-sj;
  if(!std::isfinite(numerator) || !std::isfinite(denominator) || denominator<=0.)
  {out.reason="WEIGHT_FAILURE";return out;}
  const double t=numerator/denominator;
  if(!std::isfinite(t) || t<0. || t>1.) {out.reason="WEIGHT_FAILURE";return out;}
  // 固定2^-52格点使theta、beta的精确实数和为1，保持原无界delta-phase等价。
  out.theta=std::ldexp(std::floor(std::ldexp(t,52)),-52);out.beta=1.-out.theta;
  if(!std::isfinite(out.theta) || !std::isfinite(out.beta) ||
    out.theta<0. || out.theta>1. || out.beta<0. || out.beta>1.)
  {out.reason="WEIGHT_FAILURE";return out;}
  out.weights_valid=true;out.residual.reserve(p.columns);
  try {
    for(int l=0;l<p.columns;++l) {
      const I first=I(out.theta)*I(p.a[j*p.columns+l]);
      const I second=I(out.beta)*I(p.a[k*p.columns+l]);
      const I partial=I(p.a[i*p.columns+l])-first;
      const I residual=partial-second;
      out.residual.push_back(residual);
      // 零列也执行；D加法失败时仍保留本列R及此前已完成的D。
      out.defect=out.defect+I(residual.magnitude());
    }
    const I first=I(out.theta)*I(p.b[j]),second=I(out.beta)*I(p.b[k]);
    const I rhs=first+second;out.upper=rhs+out.defect;out.has_bound=true;
    out.accepted=out.upper.hi<=p.b[i];out.reason=out.accepted?"IMPLIED":"NOT_IMPLIED";
  }catch(const std::runtime_error &) {out.reason="INTERVAL_FAILURE";}
  return out;
}
}

Result build(const n::Problem & p,double scale0)
{
  const auto started=Clock::now();Result out;validate(p,scale0);const int m=p.b.size();
  out.pairs.reserve(m/2);bool have_key=false;double previous=0.;
  for(int i=0;i+1<m;i+=2) {
    if(p.a[i*p.columns]!=scale0) {continue;}
    bool opposite=true;
    for(int j=0;j<p.columns;++j) {
      // 数学binary64值比较，原有正负零位不在完整矩阵中改写。
      if(p.a[(i+1)*p.columns+j]!=-p.a[i*p.columns+j]) {opposite=false;break;}
    }
    const double key=p.a[i*p.columns+1];
    if(!opposite || (have_key && key<=previous)) {continue;}
    out.pairs.push_back({i,i+1,key});previous=key;have_key=true;
  }
  {
    std::vector<bool> kept(m,true);int pop_order=0;
    out.attempts.reserve(4*out.pairs.size());
    for(int sign:{1,-1}) {
      std::vector<std::size_t> stack;stack.reserve(out.pairs.size());
      for(std::size_t next=0;next<out.pairs.size();++next) {
        stack.push_back(next);
        while(stack.size()>=3) {
          const auto & j=out.pairs[stack[stack.size()-3]];
          const auto & i=out.pairs[stack[stack.size()-2]];
          const auto & k=out.pairs[stack.back()];
          const int middle=sign==1?i.positive:i.negative;
          out.attempts.push_back(attempt(p,sign,sign==1?j.positive:j.negative,
            middle,sign==1?k.positive:k.negative,j.key,i.key,k.key));
          auto & result=out.attempts.back();if(!result.accepted) {break;}
          result.pop_order=++pop_order;kept[middle]=false;stack.erase(stack.end()-2);
        }
      }
    }
    out.retained.reserve(m);for(int i=0;i<m;++i) {if(kept[i]) {out.retained.push_back(i);}}
  }
  out.construction_s=std::chrono::duration<double>(Clock::now()-started).count();return out;
}
}
