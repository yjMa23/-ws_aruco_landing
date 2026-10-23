// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "current_state_taylor.hpp"
#include <cfenv>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::native_continuous_offline
{
namespace
{
using I=Interval;
void validate_time(I h)
{
  if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}
  if(!std::isfinite(h.lo) || !std::isfinite(h.hi) || h.lo>h.hi) {throw std::invalid_argument("invalid elapsed interval");}
}
}
Interval quadratic_reference(const std::array<double,3> & mean,int derivative,Interval h)
{
  validate_time(h);
  if(derivative<0 || derivative>6) {throw std::invalid_argument("invalid reference derivative");}
  for(double v:mean) {if(!std::isfinite(v)) {throw std::invalid_argument("nonfinite reference");}}
  if(derivative==0) {return I(mean[0])+h*I(mean[1])+joint_strip_offline::square(h)*I(mean[2])/I(2.);}
  if(derivative==1) {return I(mean[1])+h*I(mean[2]);}
  return derivative==2?I(mean[2]):I();
}
CurrentStateTaylor::CurrentStateTaylor(const Bounds & bounds,double jerk_cap):jerk_(jerk_cap)
{
  validate_time(I());
  if(!std::isfinite(jerk_) || jerk_<0.) {throw std::invalid_argument("invalid physical jerk cap");}
  for(int d=0;d<3;++d) {
    const auto & b=bounds[d];if(!std::isfinite(b[0]) || !std::isfinite(b[1]) || b[0]>b[1]) {throw std::invalid_argument("invalid current state bounds");}
    mean_[d]=b[0]/2.+b[1]/2.;initial_error_[d]=I(b[0],b[1])-I(mean_[d]);
  }
}
Interval CurrentStateTaylor::error(int derivative,Interval h) const
{
  validate_time(h);
  if(derivative<0 || derivative>2) {throw std::invalid_argument("invalid state derivative");}
  I value=initial_error_[derivative];
  if(derivative==0) {value=value+h*initial_error_[1]+joint_strip_offline::square(h)*initial_error_[2]/I(2.);}
  else if(derivative==1) {value=value+h*initial_error_[2];}
  // 整个cell共用绝对时差上界；有符号多项式项保持，不裁掉舍入造成的负下端。
  const I radius(h.magnitude());I remainder=I(jerk_)*radius;
  if(derivative<2) {remainder=remainder*radius/I(2.);}
  if(derivative==0) {remainder=remainder*radius/I(3.);}
  return value+I(-remainder.hi,remainder.hi);
}
}
