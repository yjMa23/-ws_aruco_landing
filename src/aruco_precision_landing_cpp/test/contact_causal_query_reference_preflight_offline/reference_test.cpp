// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "reference.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <limits>
namespace q=aruco_precision_landing_cpp::causal_query_reference_preflight_offline;
TEST(EndpointReference,FixedOrderUsesBothAsymmetricEndpointMidpoints)
{
  const auto r=q::from_endpoints({q::I(1.,3.),q::I(2.,6.)});
  EXPECT_DOUBLE_EQ(r[0],2.);EXPECT_DOUBLE_EQ(r[1],2./.16);EXPECT_DOUBLE_EQ(r[2],0.);
}
TEST(EndpointReference,ReferenceIsOnlyNominalAndDoesNotReplaceEndpointIntervals)
{
  const std::array<q::I,2> bounds{q::I(4.9,5.1),q::I(4.91,5.15)};
  const auto r=q::from_endpoints(bounds);EXPECT_DOUBLE_EQ(bounds[0].lo,4.9);
  EXPECT_DOUBLE_EQ(r[0],4.9/2.+5.1/2.);EXPECT_DOUBLE_EQ(r[1],((4.91/2.+5.15/2.)-r[0])/.16);
}
TEST(EndpointReference,LargeSameSignMidpointDoesNotOverflow)
{const auto r=q::from_endpoints({q::I(1e308),q::I(1e308)});EXPECT_DOUBLE_EQ(r[0],1e308);EXPECT_DOUBLE_EQ(r[1],0.);}
TEST(EndpointReference,NonfiniteAndInvertedInputCannotCreateReference)
{
  EXPECT_THROW(q::from_endpoints({q::I(std::numeric_limits<double>::infinity()),q::I(0.)}),std::exception);
  EXPECT_THROW(q::from_endpoints({q::I(2.,1.),q::I(0.)}),std::exception);
}
TEST(EndpointReference,SlopeOverflowFails)
{EXPECT_THROW(q::from_endpoints({q::I(-1e308),q::I(1e308)}),std::exception);}
TEST(ReferenceDifference,NonzeroQuadraticDifferenceIsOutwardForAllDerivatives)
{
  const std::array<double,3> old{1.,2.,3.},current{.5,1.,0.};
  for(int d=0;d<3;++d) {const auto bound=q::difference(old,current,d,q::I(.1,.16));
    for(double t:{.1,.13,.16}) {const double value=d==0?.5+t+1.5*t*t:d==1?1.+3.*t:3.;EXPECT_LE(bound.lo,value);EXPECT_GE(bound.hi,value);}}
}
TEST(ReferenceDifference,EqualReferencesRemainOutwardAroundZero)
{const std::array<double,3> r{1.,2.,3.};const auto b=q::difference(r,r,0,q::I(0.,1.));EXPECT_LE(b.lo,0.);EXPECT_GE(b.hi,0.);}
TEST(ReferenceDifference,BadTimeDerivativeAndNonfiniteReferenceFail)
{
  const std::array<double,3> r{};
  EXPECT_THROW(q::difference(r,r,3,q::I(0.,.1)),std::exception);
  EXPECT_THROW(q::difference(r,r,0,q::I(-.1,.1)),std::exception);
  EXPECT_THROW(q::difference(r,r,0,q::I(0.,1.01)),std::exception);
  auto bad=r;bad[2]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(q::difference(bad,r,0,q::I(0.,.1)),std::exception);
}
TEST(EndpointReference,NonNearestRoundingCannotCreatePublishedCoefficients)
{
  const int previous=std::fegetround();std::fesetround(FE_UPWARD);
  EXPECT_THROW(q::from_endpoints({q::I(1.),q::I(2.)}),std::exception);std::fesetround(previous);
}

TEST(EndpointReference,MutatedInvertedIntervalFailsAtInterface)
{
  q::I invalid;invalid.lo=2.;invalid.hi=1.;
  EXPECT_THROW(q::from_endpoints({invalid,q::I(0.)}),std::exception);
}
TEST(ReferenceDifference,MutatedNonfiniteTimeCannotBypassAccelerationDerivative)
{
  q::I invalid;invalid.lo=std::numeric_limits<double>::quiet_NaN();
  const std::array<double,3> r{};
  EXPECT_THROW(q::difference(r,r,2,invalid),std::exception);
}
