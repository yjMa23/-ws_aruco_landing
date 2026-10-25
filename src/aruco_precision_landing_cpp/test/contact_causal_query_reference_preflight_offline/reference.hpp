// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_joint_strip_offline/interval.hpp"
#include <cfenv>
namespace aruco_precision_landing_cpp::causal_query_reference_preflight_offline
{
using I=joint_strip_offline::Interval;
/**
 * @brief 从本次两个已认证位置区间生成固定0/.16秒仿射名义参考，米或连续角弧度。
 * @param endpoint 采样origin与origin+.16的位置区间；不修改输入或实际UAV状态。
 * @return p/v/a三个实际binary64系数，中点先除2再相加、割线速度、零加速度。
 * @throws std::runtime_error 非法区间、浮点环境或运算溢出；不提供健康/源/控制资格。
 */
inline std::array<double,3> from_endpoints(const std::array<I,2> & endpoint)
{
  if(std::fegetround()!=FE_TONEAREST||(_mm_getcsr()&0xe040)!=0) {throw std::runtime_error("reference floating point environment");}
  for(const auto & e:endpoint) {if(!std::isfinite(e.lo)||!std::isfinite(e.hi)||e.lo>e.hi) {throw std::runtime_error("invalid endpoint interval");}}
  const double p=endpoint[0].lo/2.+endpoint[0].hi/2.,last=endpoint[1].lo/2.+endpoint[1].hi/2.;
  const double v=(last-p)/.16;
  if(!std::isfinite(p)||!std::isfinite(v)) {throw std::runtime_error("reference overflow");}
  return {p,v,0.};
}
/**
 * @brief 同一origin/坐标的两个二次参考之差的外向区间，不重用旧误差上界。
 * @param old/current 实际发布的p/v/a系数；derivative取0/1/2，period为原[0,1]秒cell。
 * @return r_old^(d)-r_current^(d)区间，单位依次m或rad、每秒、每秒平方。
 * @throws std::exception 非有限、非法时域/导数或浮点环境；仅数值外包，无状态副作用。
 */
inline I difference(const std::array<double,3> & old,const std::array<double,3> & current,int derivative,I period)
{
  if(std::fegetround()!=FE_TONEAREST||(_mm_getcsr()&0xe040)!=0||derivative<0||derivative>2||!std::isfinite(period.lo)||!std::isfinite(period.hi)||period.lo>period.hi||period.lo<0.||period.hi>1.) {throw std::runtime_error("reference difference contract");}
  std::array<I,3> c;for(int j=0;j<3;++j) {c[j]=I(old[j])-I(current[j]);}
  // 差系数先用区间相减，再与同一时间多项式运算，承担实际发布系数的舍入。
  if(derivative==0) {return c[0]+c[1]*period+c[2]*joint_strip_offline::square(period)/I(2.);}
  return derivative==1?c[1]+c[2]*period:c[2];
}
}
