// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "bernstein_support.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include <limits>
namespace b=aruco_precision_landing_cpp::bernstein_support_offline;
using I=b::Interval;
using Problem=aruco_precision_landing_cpp::native_support_offline::Problem;

TEST(BernsteinSupport,JointPositionVelocityRelationSurvivesWholeInterval)
{
  const Problem p{2,{1.,1.,-1.,-1.},{0.,0.}};
  const auto result=b::support_controls(p,{.5,.5,-.5,-.5},{{I(.004),I(0.)},{I(.004),I(.004)}},{I(),I()});
  ASSERT_EQ(result.size(),2u);
  EXPECT_GE(result[0].upper,.004);EXPECT_LT(result[0].upper,.004+1e-12);
  EXPECT_GE(result[1].upper,0.);EXPECT_LT(result[1].upper,1e-12);
  const auto whole=b::bernstein_range({I(result[0].upper),I(result[1].upper)},I(0.,1.));
  EXPECT_LT(whole.hi,.005);EXPECT_GT(.004+.004*1.,.005);
  for(double u:{-1.,1.}) {for(int k=0;k<=100;++k) {
      const double h=k/100.;const double exact=.004*u-.004*h*u;
      const auto envelope=b::bernstein_range({I(result[0].upper),I(result[1].upper)},I(h));
      EXPECT_LE(exact,envelope.hi);
  }}
}
TEST(BernsteinSupport,ArbitraryTransformAndClippingKeepAllVertices)
{
  const Problem p{2,{1.,1.,-1.,-1.},{.5,.5}};
  for(const auto & transform:{std::vector<double>{0.,0.,0.,0.},std::vector<double>{10.,-7.,-3.,4.}}) {
    const auto out=b::support_controls(p,transform,{{I(-.2,.3),I(-.6,.4)}},{I(-.01,.02)});
    for(const auto & x:std::vector<std::vector<double>>{{-1.,.5},{-1.,1.},{.5,-1.},{1.,-1.},{1.,-.5},{-.5,1.}}) {
      double maximum=.02;for(int j=0;j<2;++j) {maximum+=std::max((j?-.6:-.2)*x[j],(j?.4:.3)*x[j]);}
      EXPECT_LE(maximum,out[0].upper);
    }
    for(double weight:out[0].weights) {EXPECT_GE(weight,0.);}
  }
}
TEST(BernsteinSupport,ZeroRowsAndSevenDimensionalUnitbox)
{
  b::Controls q(1,std::vector<I>(7));for(int j=0;j<7;++j) {q[0][j]=I((j-3.)/8.,(j-3.)/8.+.001);}
  const auto out=b::support_controls(Problem{7,{},{}},{},q,{I(.1)});ASSERT_TRUE(out[0].unitbox);
  for(int bits=0;bits<128;++bits) {
    double value=.1;for(int j=0;j<7;++j) {const double u=(bits&(1<<j))?1.:-1.;value+=std::max(q[0][j].lo*u,q[0][j].hi*u);}
    EXPECT_LE(value,out[0].upper);
  }
}
TEST(BernsteinSupport,NegativeSupportIsNotTruncated)
{
  const auto out=b::support_controls(Problem{1,{-1.},{-.5}},{-1.},{{I(-1.)}},{I(0.)});
  EXPECT_GE(out[0].upper,-.5);EXPECT_LT(out[0].upper,-.49);
}
TEST(BernsteinSupport,PowerConversionAndWholeSubinterval)
{
  const auto controls=b::bernstein_controls({I(1.),I(-2.),I(1.)},0.,1.);
  ASSERT_EQ(controls.size(),3u);EXPECT_LE(controls[0].lo,1.);EXPECT_GE(controls[0].hi,1.);
  EXPECT_LE(controls[1].lo,0.);EXPECT_GE(controls[1].hi,0.);
  const auto range=b::bernstein_range(controls,I(.25,.75));
  EXPECT_LE(range.lo,.0625);EXPECT_GE(range.hi,.5625);EXPECT_LT(range.hi,.563);
  const auto shifted=b::bernstein_controls({I(1.),I(-2.),I(1.)},-2.,3.);
  const auto point=b::bernstein_range(shifted,I(.4));EXPECT_LE(point.lo,1.);EXPECT_GE(point.hi,1.);
}
TEST(BernsteinSupport,DegreeZeroSevenEndpointsAndDegenerateDomain)
{
  const auto constant=b::bernstein_controls({I(-2.,3.)},-1.,1.);
  const auto range=b::bernstein_range(constant,I(.3,.7));EXPECT_LE(range.lo,-2.);EXPECT_GE(range.hi,3.);
  std::vector<I> seventh(8);seventh[7]=I(1.);
  const auto controls=b::bernstein_controls(seventh,0.,1.);
  EXPECT_LE(b::bernstein_range(controls,I(0.)).lo,0.);EXPECT_GE(b::bernstein_range(controls,I(0.)).hi,0.);
  EXPECT_LE(b::bernstein_range(controls,I(1.)).lo,1.);EXPECT_GE(b::bernstein_range(controls,I(1.)).hi,1.);
  const auto small=b::bernstein_range(controls,I(.25,.5));EXPECT_LE(small.lo,std::pow(.25,7));EXPECT_GE(small.hi,std::pow(.5,7));EXPECT_LT(small.hi,.008);
  const auto collapsed=b::bernstein_controls({I(1.),I(2.),I(3.)},2.,2.);
  for(const auto & value:collapsed) {EXPECT_LE(value.lo,17.);EXPECT_GE(value.hi,17.);}
}
TEST(BernsteinSupport,InvalidShapeBoundsAndNonfiniteAreRejected)
{
  const Problem good{1,{1.},{1.}};
  EXPECT_THROW(b::support_controls(Problem{0,{},{}},{},{{I()}},{I()}),std::invalid_argument);
  EXPECT_THROW(b::support_controls(good,{},{{I()}},{I()}),std::invalid_argument);
  EXPECT_THROW(b::support_controls(good,{1.},{},{I()}),std::invalid_argument);
  EXPECT_THROW(b::support_controls(good,{1.},{{I(),I()}},{I()}),std::invalid_argument);
  EXPECT_THROW(b::support_controls(good,{1.},{{I()}},{}),std::invalid_argument);
  EXPECT_THROW(b::support_controls(good,{std::numeric_limits<double>::infinity()},{{I()}},{I()}),std::invalid_argument);
  I broken;broken.lo=1.;broken.hi=-1.;
  EXPECT_THROW(b::support_controls(good,{1.},{{broken}},{I()}),std::invalid_argument);
  EXPECT_THROW(b::bernstein_controls({},0.,1.),std::invalid_argument);
  EXPECT_THROW(b::bernstein_controls(std::vector<I>(9),0.,1.),std::invalid_argument);
  EXPECT_THROW(b::bernstein_controls({I()},1.,0.),std::invalid_argument);
  EXPECT_THROW(b::bernstein_range({I()},I(-.1,0.)),std::invalid_argument);
  EXPECT_THROW(b::bernstein_range({},I(.5)),std::invalid_argument);
  EXPECT_THROW(b::bernstein_range({I()},I(0.,1.1)),std::invalid_argument);
}
TEST(BernsteinSupport,OverflowAndWrongRoundingFailExplicitly)
{
  EXPECT_THROW(b::support_controls(Problem{1,{1.},{1.}},{1e308},{{I(1e308)}},{I()}),std::runtime_error);
  EXPECT_THROW(b::bernstein_controls({I(0.),I(0.),I(1.)},1e300,2e300),std::runtime_error);
  const int old=std::fegetround();ASSERT_EQ(std::fesetround(FE_UPWARD),0);
  EXPECT_THROW(b::support_controls(Problem{1,{},{}},{},{{I()}},{I()}),std::runtime_error);
  EXPECT_THROW(b::bernstein_controls({I()},0.,1.),std::runtime_error);
  EXPECT_THROW(b::bernstein_range({I()},I()),std::runtime_error);
  EXPECT_EQ(std::fesetround(old),0);
}
