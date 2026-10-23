// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "current_state_taylor.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include <limits>
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
using I=n::Interval;
using Bounds=n::CurrentStateTaylor::Bounds;
Bounds sample_bounds() {return {{{-.002,.003},{-.01,.02},{-.1,.2}}};}
long double polynomial(const std::array<double,3> & c,int d,long double h)
{return d==0?c[0]+h*c[1]+h*h*c[2]/2.:d==1?c[1]+h*c[2]:c[2];}
void contains(I box,long double value)
{EXPECT_LE(static_cast<long double>(box.lo),value);EXPECT_GE(static_cast<long double>(box.hi),value);}
TEST(CurrentStateTaylor,OneQuadraticHasConsistentDerivatives)
{
  const std::array<double,3> c{-1.5,.25,-.125};
  for(int d=0;d<3;++d) {
    const auto box=n::quadratic_reference(c,d,I(-.2,.3));
    for(int k=0;k<=100;++k) {contains(box,polynomial(c,d,-.2L+k*.005L));}
  }
  for(int d=3;d<=6;++d) {const auto zero=n::quadratic_reference(c,d,I(-2.,2.));EXPECT_DOUBLE_EQ(zero.lo,0.);EXPECT_DOUBLE_EQ(zero.hi,0.);}
}
TEST(CurrentStateTaylor,AllInitialBoxCornersAndSignedTimes)
{
  const auto bounds=sample_bounds();const n::CurrentStateTaylor state(bounds,0.);
  for(int corner=0;corner<8;++corner) {
    std::array<double,3> c;for(int d=0;d<3;++d) {c[d]=bounds[d][(corner>>d)&1]-state.mean_pva()[d];}
    for(int k=0;k<=100;++k) {const double h=-2.+k*.04;
      for(int d=0;d<3;++d) {contains(state.error(d,I(h)),polynomial(c,d,h));}
    }
  }
}
TEST(CurrentStateTaylor,CubicRemainderBothSignsOnWholeCells)
{
  const auto bounds=sample_bounds();const double J=.03;const n::CurrentStateTaylor state(bounds,J);
  for(int corner=0;corner<8;++corner) {
    std::array<double,3> c;for(int d=0;d<3;++d) {c[d]=bounds[d][(corner>>d)&1]-state.mean_pva()[d];}
    for(int d=0;d<3;++d) {const I box=state.error(d,I(-.2,.3));
      for(int k=0;k<=100;++k) {const long double h=-.2L+k*.005L;
        for(int sign:{-1,1}) {
          const long double r=sign*static_cast<long double>(J)*(d==0?h*h*h/6.:d==1?h*h/2.:h);
          contains(box,polynomial(c,d,h)+r);
        }
      }
    }
  }
}
TEST(CurrentStateTaylor,HarmonicPhysicalTruthAndDerivatives)
{
  for(double w:{0.,.3,1.3,3.}) {for(double phase:{-.31,0.,.2}) {
      const double amplitude=.1;const std::array<double,3> initial{1.25+amplitude*std::sin(phase),-.1+amplitude*w*std::cos(phase),-amplitude*w*w*std::sin(phase)};
      Bounds bounds;for(int d=0;d<3;++d) {bounds[d]={initial[d]-1e-12,initial[d]+1e-12};}
      const I J=I(amplitude)*I(w)*I(w)*I(w);const n::CurrentStateTaylor state(bounds,J.hi);
      for(int cell=0;cell<20;++cell) {const I h(cell*.1,(cell+1)*.1);
        for(int d=0;d<3;++d) {const I error=state.error(d,h);
          for(int point=0;point<=10;++point) {const long double t=h.lo+(h.hi-h.lo)*point/10.L,angle=static_cast<long double>(phase)+w*t;
            const long double truth=d==0?1.25L-.1L*t+amplitude*std::sin(angle):d==1?-.1L+amplitude*w*std::cos(angle):-amplitude*w*w*std::sin(angle);
            contains(error,truth-polynomial(state.mean_pva(),d,t));
          }
        }
      }
  }}
}
TEST(CurrentStateTaylor,NonalignedOriginRoundoffIsCovered)
{
  const n::CurrentStateTaylor state(sample_bounds(),.1);
  const I first=I(1009.65)+I(0.,.005)-I(1009.65);EXPECT_LT(first.lo,0.);
  for(int d=0;d<3;++d) {
    EXPECT_NO_THROW(state.error(d,first));
    EXPECT_NO_THROW(n::quadratic_reference(state.mean_pva(),d,first));
  }
  const I aged=I(1010.65)+I(0.,1.)-I(1009.65);EXPECT_LE(aged.lo,1.);EXPECT_GE(aged.hi,2.);
  for(int d=0;d<3;++d) {EXPECT_NO_THROW(state.error(d,aged));}
}
TEST(CurrentStateTaylor,RejectsMalformedBoundsJerkOrderAndTime)
{
  const double bad=std::numeric_limits<double>::quiet_NaN(),inf=std::numeric_limits<double>::infinity();
  for(double J:{-1.,bad,inf}) {EXPECT_THROW(n::CurrentStateTaylor(sample_bounds(),J),std::invalid_argument);}
  for(const auto & b:std::array<std::array<double,2>,3>{{{1.,0.},{bad,1.},{0.,inf}}}) {auto bounds=sample_bounds();bounds[0]=b;EXPECT_THROW(n::CurrentStateTaylor(bounds,.1),std::invalid_argument);}
  const n::CurrentStateTaylor state(sample_bounds(),.1);I h;h.lo=bad;
  EXPECT_THROW(state.error(0,h),std::invalid_argument);
  EXPECT_THROW(state.error(-1,I()),std::invalid_argument);
  EXPECT_THROW(state.error(3,I()),std::invalid_argument);
  EXPECT_THROW(n::quadratic_reference(state.mean_pva(),7,I()),std::invalid_argument);
  EXPECT_THROW(n::quadratic_reference({bad,0.,0.},0,I()),std::invalid_argument);
  EXPECT_THROW(n::quadratic_reference({inf,0.,0.},0,I()),std::invalid_argument);
  const double huge=std::numeric_limits<double>::max();EXPECT_THROW(n::quadratic_reference({1.,1.,1.},0,I(huge)),std::runtime_error);
}
TEST(CurrentStateTaylor,RejectsChangedFloatingPointMode)
{
  const n::CurrentStateTaylor state(sample_bounds(),.1);const int saved=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(n::CurrentStateTaylor(sample_bounds(),.1),std::runtime_error);
  EXPECT_THROW(state.error(0,I()),std::runtime_error);
  EXPECT_THROW(n::quadratic_reference(state.mean_pva(),0,I()),std::runtime_error);
  EXPECT_EQ(std::fesetround(saved),0);
}
