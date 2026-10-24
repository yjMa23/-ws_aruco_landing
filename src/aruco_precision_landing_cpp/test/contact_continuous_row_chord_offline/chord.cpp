// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "chord.hpp"
#include <cfenv>
#include <cmath>
#include <limits>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::continuous_row_chord_offline
{
namespace
{
void mode() {if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("invalid rounding environment");}}
void check(const Specification & s)
{
  mode();const auto n=s.scale.size();if((n!=2 && n!=7) || s.harmonic!=(n==7) || !std::isfinite(s.frequency) ||
    !std::isfinite(s.amplitude) || s.amplitude<0. || !std::isfinite(s.radius) || s.radius<0. ||
    !std::all_of(s.scale.begin(),s.scale.end(),[](double x){return std::isfinite(x)&&x>0.;})) {throw std::invalid_argument("invalid original specification");}
}
}
std::vector<I> analytic(const Specification & spec,I s,int d)
{
  check(spec);if(!std::isfinite(s.lo)||!std::isfinite(s.hi)||s.lo>s.hi) {throw std::invalid_argument("invalid time interval");}if(d!=0 && d!=2) {throw std::invalid_argument("position or second derivative required");}
  std::array<I,7> g{};if(d==0) {g[0]=I(1.);g[1]=s;}
  if(spec.harmonic) {const I w(spec.frequency),w2=joint_strip_offline::square(w);const auto trig=joint_strip_offline::sine_cosine(w*s);const I sn=trig[0],cs=trig[1];
    if(d==0) {g[2]=sn;g[3]=cs-I(1.);g[4]=s*cs;g[5]=-s*sn;}
    else {g[2]=-w2*sn;g[3]=-w2*cs;g[4]=-I(2.)*w*sn-w2*s*cs;g[5]=-I(2.)*w*cs+w2*s*sn;}
  }
  std::vector<I> out;for(std::size_t j=0;j<spec.scale.size();++j) {out.push_back(g[j]*I(spec.scale[j]));}return out;
}
I remainder(const Specification & spec,I s)
{check(spec);return I(spec.amplitude)*joint_strip_offline::square(I(spec.radius))*joint_strip_offline::square(s)/I(2.);}
double curvature(const Specification & spec,I s,double acceleration)
{I bound(std::abs(acceleration));for(auto x:analytic(spec,s,2)) {bound=bound+I(x.magnitude());}return bound.hi;}
double maximum(double a,double b,double M,I width)
{
  mode();if(!std::isfinite(a)||!std::isfinite(b)||!std::isfinite(M)||M<0.||!std::isfinite(width.lo)||!std::isfinite(width.hi)||width.lo<=0.||width.lo>width.hi) {throw std::invalid_argument("invalid chord");}
  if(M==0.) {return std::max(a,b);}const double c=(I(M)*joint_strip_offline::square(width)/I(2.)).hi;
  if((I(b)-I(a)).lo>=c) {return b;}if((I(a)-I(b)).lo>=c) {return a;}
  // 极小曲率时不用倒数，避免1/c溢出；该退化界仍覆盖全t且不改验收门。
  if(c<std::numeric_limits<double>::min()) {return (I(std::max(a,b))+I(c)/I(4.)).hi;}
  return ((I(a)+I(b))/I(2.)+I(c)/I(4.)+joint_strip_offline::square(I(b)-I(a))/(I(4.)*I(c))).hi;
}
}
