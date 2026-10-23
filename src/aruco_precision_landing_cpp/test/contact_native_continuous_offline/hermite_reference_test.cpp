// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_continuous.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <limits>
namespace nc=aruco_precision_landing_cpp::native_continuous_offline;
TEST(HermiteReference,SharedEndpointPositionVelocityAcceleration)
{
  const nc::HermiteReference::Centers values{{{1.,2.,-.5},{-.25,.5,.125},{.25,-.75,.5}}};
  const nc::HermiteReference r(values);
  for(int d=0;d<3;++d) {for(int k=0;k<3;++k) {
      const auto v=r.value(d,nc::Interval(std::array<double,3>{.05,.25,1.}[k]));
      EXPECT_DOUBLE_EQ(v.lo,values[d][k]);EXPECT_DOUBLE_EQ(v.hi,values[d][k]);
  }}
}
TEST(HermiteReference,ConstantOffsetDoesNotInflateHighDerivativeRanges)
{
  const nc::HermiteReference r({{{5.,5.,5.},{0.,0.,0.},{0.,0.,0.}}});
  const auto v=r.value(0,{0.,1.});EXPECT_LE(v.lo,5.);EXPECT_GE(v.hi,5.);
  EXPECT_LT(v.hi-v.lo,1e-10);
  for(double x:r.derivative_caps456()) {EXPECT_LT(x,1e-10);}
}
TEST(HermiteReference,AffineFunctionAndFirstSegmentExtrapolation)
{
  const nc::HermiteReference r({{{.05,.25,1.},{1.,1.,1.},{0.,0.,0.}}});
  for(int k=0;k<=200;++k) {
    const double t=static_cast<double>(k)/200.;const auto p=r.value(0,nc::Interval(t)),v=r.value(1,nc::Interval(t));
    EXPECT_LE(p.lo,t);EXPECT_GE(p.hi,t);EXPECT_LE(v.lo,1.);EXPECT_GE(v.hi,1.);
    EXPECT_LT(p.hi-p.lo,1e-10);
  }
}
TEST(HermiteReference,HighDerivativeAtJoinIncludesBothOneSidedValues)
{
  const nc::HermiteReference r({{{0.,0.,1.},{0.,0.,0.},{0.,0.,0.}}});
  const auto v=r.value(4,nc::Interval(.25));EXPECT_LT(v.lo,-100.);EXPECT_GE(v.hi,0.);
  EXPECT_GE(r.derivative_caps456()[0],-v.lo);EXPECT_DOUBLE_EQ(r.value(6,{0.,1.}).hi,0.);
}
TEST(HermiteReference,RejectsInvalidCentersDomainAndRounding)
{
  nc::HermiteReference::Centers a{};a[0][0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((nc::HermiteReference{a}),std::invalid_argument);
  const nc::HermiteReference r({});EXPECT_THROW(r.value(-1,{0.,1.}),std::invalid_argument);
  EXPECT_THROW(r.value(7,{0.,1.}),std::invalid_argument);
  EXPECT_THROW(r.value(0,{-1e-30,0.}),std::invalid_argument);
  EXPECT_THROW(r.value(0,{0.,1.00001}),std::invalid_argument);
  nc::Interval bad;bad.lo=1.;bad.hi=0.;EXPECT_THROW(r.value(0,bad),std::invalid_argument);
  const int old=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW((nc::HermiteReference{nc::HermiteReference::Centers{}}),std::runtime_error);
  EXPECT_THROW(r.value(0,{0.,1.}),std::runtime_error);
  EXPECT_EQ(std::fegetround(),FE_DOWNWARD);EXPECT_EQ(std::fesetround(old),0);
}
