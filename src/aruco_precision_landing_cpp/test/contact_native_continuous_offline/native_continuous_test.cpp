// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_continuous.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include <limits>
namespace nc=aruco_precision_landing_cpp::native_continuous_offline;
TEST(NativeContinuous,ZeroAndCompleteClosedGrid)
{
  const nc::Envelope model;const auto cells=model.predict({});
  EXPECT_DOUBLE_EQ(cells.front().left,0.);EXPECT_DOUBLE_EQ(cells.back().right,1.);
  for(int k=0;k<200;++k) {
    if(k>0) {EXPECT_DOUBLE_EQ(cells[k-1].right,cells[k].left);}
    for(const auto & axis:cells[k].error) {for(auto v:axis) {EXPECT_LE(v.lo,0.);EXPECT_GE(v.hi,0.);}}
    for(double radius:cells[k].balls) {EXPECT_GT(radius,0.);EXPECT_LT(radius,2e-9);}
  }
}
TEST(NativeContinuous,AffineExtrapolationAnchorAndEnd)
{
  nc::Input in;for(int axis=0;axis<6;++axis) {
    for(int k=0;k<3;++k) {
      const double t=std::array<double,3>{.05,.25,1.}[k];
      in.anchor[axis][0][k]=nc::Interval(.2+.3*t);in.anchor[axis][1][k]=nc::Interval(.3);
    }
  }
  const auto out=nc::Envelope().predict(in);
  for(const auto & c:out) {for(double t:{c.left,(c.left+c.right)/2.,c.right}) {
      EXPECT_LE(c.error[0][0].lo,.2+.3*t);EXPECT_GE(c.error[0][0].hi,.2+.3*t);
      EXPECT_LE(c.error[0][1].lo,.3);EXPECT_GE(c.error[0][1].hi,.3);
    }}
}
TEST(NativeContinuous,SixthDegreeRemainderAndAngularBall)
{
  nc::Input in;in.roll_rate_max=2.;in.pitch_rate_max=3.;
  for(int axis=0;axis<6;++axis) {
    in.derivative_cap[axis]={360.,720.,720.};
    for(int k=0;k<3;++k) {
      const double t=std::array<double,3>{.05,.25,1.}[k];
      in.anchor[axis][0][k]=nc::Interval(std::pow(t,6));
      in.anchor[axis][1][k]=nc::Interval(6.*std::pow(t,5));
      in.anchor[axis][2][k]=nc::Interval(30.*std::pow(t,4));
    }
  }
  for(const auto & c:nc::Envelope().predict(in)) {
    for(double t:{c.left,(c.left+c.right)/2.,c.right}) {
      const std::array<double,3> expected{std::pow(t,6),6.*std::pow(t,5),30.*std::pow(t,4)};
      for(int j=0;j<3;++j) {EXPECT_LE(c.error[0][j].lo,expected[j]);EXPECT_GE(c.error[0][j].hi,expected[j]);}
    }
    EXPECT_GT(c.balls[3],3.*c.error[0][1].magnitude());
  }
}
TEST(NativeContinuous,RejectInvalidCapsAndMutableIntervals)
{
  const nc::Envelope model;nc::Input in;in.derivative_cap[0][0]=-1.;
  EXPECT_THROW(model.predict(in),std::invalid_argument);in={};
  in.pitch_rate_max=std::numeric_limits<double>::infinity();EXPECT_THROW(model.predict(in),std::invalid_argument);
  in={};in.anchor[5][2][2].lo=1.;EXPECT_THROW(model.predict(in),std::invalid_argument);
  in={};in.anchor[0][0][0].hi=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(model.predict(in),std::invalid_argument);
}
TEST(NativeContinuous,RejectNonNearestWithoutChangingMode)
{
  const nc::Envelope model;const int old=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(model.predict({}),std::runtime_error);
  EXPECT_THROW(nc::Envelope{},std::runtime_error);
  EXPECT_EQ(std::fegetround(),FE_DOWNWARD);EXPECT_EQ(std::fesetround(old),0);
}
TEST(NativeContinuous,ReuseDeterministicAndInputUnchanged)
{
  nc::Input in;in.anchor[2][0][0]=nc::Interval(-.004,.003);const nc::Envelope model;
  const auto a=model.predict(in),b=model.predict(in);
  for(int k=0;k<200;++k) {for(int j=0;j<3;++j) {
      EXPECT_DOUBLE_EQ(a[k].error[2][j].lo,b[k].error[2][j].lo);
      EXPECT_DOUBLE_EQ(a[k].error[2][j].hi,b[k].error[2][j].hi);
    }}
  EXPECT_DOUBLE_EQ(in.anchor[2][0][0].lo,-.004);EXPECT_DOUBLE_EQ(in.anchor[2][0][0].hi,.003);
}
