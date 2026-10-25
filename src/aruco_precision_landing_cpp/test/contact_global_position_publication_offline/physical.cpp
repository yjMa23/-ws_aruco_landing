// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "publication.hpp"
#include <cfenv>
#include <set>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::global_position_publication_offline
{
namespace n=native_continuous_offline;
namespace
{
void need(bool ok) {if(!ok) {throw std::invalid_argument("GLOBAL_PHYSICAL_INVALID");}}
void mode() {need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);}
void domain(double M,I t) {mode();need(std::isfinite(M)&&M>=0.&&0.<=t.lo&&t.hi<=.16);}
I hull(I a,I b) {return {std::min(a.lo,b.lo),std::max(a.hi,b.hi)};}
}
double restricted(double a,double b,double M,I t)
{
  domain(M,t);const I c=I(M)*I(.16)*I(.16)/I(2.),left=I(t.lo)/I(.16),right=I(t.hi)/I(.16),theta(left.lo,right.hi);
  const auto value=[&](I x) {return I(a)+(I(b)-I(a))*x+c*x*(I(1.)-x);};double U=std::max(value(left).hi,value(right).hi);
  if(M>0.) {
    // 驻点用区间包含精确位置；极小曲率下除数触零则保守评估整个原cell，不漏极值。
    if(c.lo<=0.) {return std::max(U,value(theta).hi);}const I point=(I(b)-I(a)+c)/(I(2.)*c);
    if(point.lo<=theta.hi&&point.hi>=theta.lo) {U=std::max(U,value(I(std::max(point.lo,theta.lo),std::min(point.hi,theta.hi))).hi);}
  }return U;
}
I secant(I a,I b,double M,I t)
{
  domain(M,t);const auto radius=[&](double x){return I(M)*(joint_strip_offline::square(I(x))+joint_strip_offline::square(I(.16)-I(x)))/(I(2.)*I(.16));};const double r=std::max(radius(t.lo).hi,radius(t.hi).hi);
  return (b-a)/I(.16)+I(-r,r);
}
Json envelope(const std::vector<Leaf> & leaves,const Mean & mean,double origin)
{
  mode();need(!leaves.empty());std::array<std::array<I,3>,6> initial{};std::array<double,6> J{};std::array<int,6> counts{};std::set<int> ids;
  for(const auto & leaf:leaves) {need(leaf.id>=0&&leaf.axis>=0&&leaf.axis<6&&ids.insert(leaf.id).second&&std::isfinite(leaf.jerk)&&leaf.jerk>=0.&&std::isfinite(leaf.curvature)&&leaf.curvature>=0.);
    const I a(-leaf.upper[0][0],leaf.upper[0][1]),b(-leaf.upper[1][0],leaf.upper[1][1]);const std::array<I,3> state{a,secant(a,b,leaf.curvature,I()),leaf.acceleration};
    for(int d=0;d<3;++d) {initial[leaf.axis][d]=counts[leaf.axis]?hull(initial[leaf.axis][d],state[d]):state[d];}++counts[leaf.axis];J[leaf.axis]=std::max(J[leaf.axis],leaf.jerk);
  }for(int count:counts) {need(count>0);}std::array<n::Cell,200> cells{};
  for(int k=0;k<200;++k) {auto & cell=cells[k];cell.left=k/200.;cell.right=(k+1)/200.;const I h(cell.left,cell.right);
    if(k<32) {std::array<int,6> seen{};for(const auto & leaf:leaves) {const I a(-leaf.upper[0][0],leaf.upper[0][1]),b(-leaf.upper[1][0],leaf.upper[1][1]);
        const std::array<I,3> state{I(-restricted(-a.lo,-b.lo,leaf.curvature,h),restricted(a.hi,b.hi,leaf.curvature,h)),secant(a,b,leaf.curvature,h),leaf.acceleration};
        for(int d=0;d<3;++d) {cell.error[leaf.axis][d]=seen[leaf.axis]?hull(cell.error[leaf.axis][d],state[d]):state[d];}++seen[leaf.axis];}
    }else {for(int axis=0;axis<6;++axis) {for(int d=0;d<3;++d) {I value=initial[axis][d];if(d==0) {value=value+h*initial[axis][1]+joint_strip_offline::square(h)*initial[axis][2]/I(2.);}else if(d==1) {value=value+h*initial[axis][2];}
          I r=I(J[axis])*I(cell.right);if(d<2) {r=r*I(cell.right)/I(2.);}if(d==0) {r=r*I(cell.right)/I(3.);}cell.error[axis][d]=value+I(-r.hi,r.hi);}}}
  }return old::snapshot(cells,mean,origin);
}
}
