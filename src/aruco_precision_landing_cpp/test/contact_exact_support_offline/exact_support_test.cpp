// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "exact_support.hpp"
#include <boost/multiprecision/cpp_int.hpp>
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include <limits>
#include <numeric>

namespace
{
namespace e=aruco_precision_landing_cpp::exact_support_offline;
using Rational=boost::multiprecision::cpp_rational;
using e::n::Problem;
Problem diagonal(double first=1.)
{return {2,{first,0.,0.,1.},{0.,0.}};}

void check_certificate(const Problem & p,const std::vector<double> & q,
  const e::ExactResult & result,const std::vector<Rational> & expected)
{
  ASSERT_TRUE(result.valid)<<result.reason;ASSERT_TRUE(result.attempted);
  ASSERT_EQ(result.lambda_exact.size(),expected.size());ASSERT_EQ(result.weights.size(),expected.size());
  ASSERT_EQ(result.positive_underflow.size(),expected.size());EXPECT_GE(result.total_s,0.);
  Rational upper=0;std::vector<Rational> residual(q.begin(),q.end());
  for(std::size_t i=0;i<expected.size();++i) {
    EXPECT_EQ(Rational(result.lambda_exact[i]),expected[i]);const double weight=result.weights[i];
    EXPECT_TRUE(std::isfinite(weight));EXPECT_GE(weight,0.);EXPECT_LE(Rational(weight),expected[i]);
    if(weight==std::numeric_limits<double>::max()) {EXPECT_EQ(Rational(weight),expected[i]);}
    else {EXPECT_LT(expected[i],Rational(std::nextafter(weight,INFINITY)));}
    EXPECT_EQ(result.positive_underflow[i],expected[i]>0 && weight==0.);
    upper+=Rational(weight)*Rational(p.b[result.rows[i]]);
    for(int j=0;j<p.columns;++j) {residual[j]-=Rational(weight)*Rational(p.a[result.rows[i]*p.columns+j]);}
  }
  for(const auto & value:residual) {if(value<0) {upper-=value;}else {upper+=value;}}
  EXPECT_LE(upper,Rational(result.bound));
}

TEST(ExactSupport, ExactZeroAndSignedZeroAreNotNegativeClipping)
{
  const Problem p{2,{1.,2.,-0.,1.},{.25,.5}};const auto result=e::construct(p,{1.,2.},{0,1});
  check_certificate(p,{1.,2.},result,{Rational(1),Rational(0)});
  ASSERT_EQ(result.weights.size(),2u);
  EXPECT_EQ(result.weights[1],0.);EXPECT_FALSE(std::signbit(result.weights[1]));EXPECT_FALSE(result.positive_underflow[1]);
  EXPECT_TRUE(std::signbit(p.a[2]));
}

TEST(ExactSupport, FixedFloorIsBelowNearestWhenNearestRoundsUp)
{
  const auto p=diagonal(10.);const auto result=e::construct(p,{1.,1.},{0,1});
  check_certificate(p,{1.,1.},result,{Rational(1)/10,Rational(1)});
  ASSERT_EQ(result.weights.size(),2u);
  EXPECT_EQ(result.weights[0],std::nextafter(.1,0.));
}

TEST(ExactSupport, SubnormalInputAndPositiveExactUnderflow)
{
  const double tiny=std::numeric_limits<double>::denorm_min();
  auto p=diagonal();auto result=e::construct(p,{tiny,1.},{0,1});
  check_certificate(p,{tiny,1.},result,{Rational(tiny),Rational(1)});
  ASSERT_EQ(result.weights.size(),2u);EXPECT_EQ(result.weights[0],tiny);
  p=diagonal(2.);result=e::construct(p,{tiny,1.},{0,1});
  check_certificate(p,{tiny,1.},result,{Rational(tiny)/2,Rational(1)});
  ASSERT_EQ(result.weights.size(),2u);
  EXPECT_EQ(result.weights[0],0.);EXPECT_TRUE(result.positive_underflow[0]);
}

TEST(ExactSupport, NormalSubnormalBoundaryUsesSameFloorContract)
{
  const double normal=std::numeric_limits<double>::min();const auto p=diagonal();
  for(double value:{normal,std::nextafter(normal,0.),std::nextafter(normal,INFINITY)}) {
    const auto result=e::construct(p,{value,1.},{0,1});
    check_certificate(p,{value,1.},result,{Rational(value),Rational(1)});
    ASSERT_EQ(result.weights.size(),2u);EXPECT_EQ(result.weights[0],value);
  }
}

TEST(ExactSupport, TrueNegativeEvenAtMinSubnormalIsRejectedAndPreserved)
{
  const double tiny=std::numeric_limits<double>::denorm_min();
  const auto result=e::construct(diagonal(),{1.,-tiny},{0,1});
  EXPECT_FALSE(result.valid);EXPECT_EQ(result.reason,"NEGATIVE_EXACT_MULTIPLIER");
  ASSERT_EQ(result.lambda_exact.size(),2u);EXPECT_EQ(Rational(result.lambda_exact[1]),-Rational(tiny));
  EXPECT_TRUE(result.weights.empty());EXPECT_TRUE(std::isnan(result.bound));
}

TEST(ExactSupport, FirstPivotRowSwapKeepsUnknownRowIdentity)
{
  const Problem p{2,{0.,2.,3.,0.},{.25,.5}};const auto result=e::construct(p,{3.,4.},{0,1});
  check_certificate(p,{3.,4.},result,{Rational(2),Rational(1)});
  EXPECT_EQ(result.rows,(std::vector<int>{0,1}));
}

TEST(ExactSupport, LaterSwapWithNegativePreviousPivotInSevenDimensions)
{
  // B转置首pivot为负，下一列必须换active行；已知正lambda由整数方程给出。
  std::vector<std::vector<double>> transposed(7,std::vector<double>(7));
  transposed[0][0]=-2.;transposed[1][2]=3.;transposed[2][1]=5.;
  for(int j=3;j<7;++j) {transposed[j][j]=j+4.;transposed[j][0]=.25;}
  Problem p;p.columns=7;p.b.assign(7,.125);std::vector<double> q(7);std::vector<Rational> expected;
  for(int j=0;j<7;++j) {expected.emplace_back(j+1);for(int i=0;i<7;++i) {p.a.push_back(transposed[i][j]);}}
  for(int j=0;j<7;++j) {for(int i=0;i<7;++i) {q[j]+=transposed[j][i]*(i+1);}}
  std::vector<int> rows(7);std::iota(rows.begin(),rows.end(),0);
  check_certificate(p,q,e::construct(p,q,rows),expected);
}

TEST(ExactSupport, SingularAndBadRowIdsRejectWithoutBasisSearch)
{
  EXPECT_EQ(e::construct({2,{1.,0.,2.,0.},{0.,0.}},{1.,0.},{0,1}).reason,"EXACT_SINGULAR");
  EXPECT_EQ(e::construct({2,{0.,0.,0.,0.},{0.,0.}},{1.,0.},{0,1}).reason,"EXACT_SINGULAR");
  for(const auto & ids:std::vector<std::vector<int>>{{0},{0,0},{-1,1},{0,2},{0,1,2}}) {
    const auto result=e::construct(diagonal(),{1.,1.},ids);EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.reason,"EXACT_BASIS_ROWS");EXPECT_EQ(result.rows,ids);EXPECT_TRUE(result.lambda_exact.empty());
  }
}

TEST(ExactSupport, InvalidDimensionsShapeAndEveryNonfiniteFieldReject)
{
  EXPECT_EQ(e::construct({3,{},{}},{1.,1.,1.},{0,1,2}).reason,"EXACT_INPUT_DIMENSIONS");
  EXPECT_EQ(e::construct(diagonal(),{1.},{0,1}).reason,"EXACT_INPUT_SHAPE");
  auto p=diagonal();p.a.pop_back();EXPECT_EQ(e::construct(p,{1.,1.},{0,1}).reason,"EXACT_INPUT_SHAPE");
  for(double value:{NAN,INFINITY,-INFINITY}) {
    p=diagonal();p.a.push_back(value);p.a.push_back(0.);p.b.push_back(0.);
    EXPECT_EQ(e::construct(p,{1.,1.},{0,1}).reason,"EXACT_NONFINITE");
    p=diagonal();p.b[0]=value;EXPECT_EQ(e::construct(p,{1.,1.},{0,1}).reason,"EXACT_NONFINITE");
    EXPECT_EQ(e::construct(diagonal(),{value,1.},{0,1}).reason,"EXACT_NONFINITE");
  }
  const int rounding=std::fegetround();std::fesetround(FE_UPWARD);
  const auto result=e::construct(diagonal(),{1.,1.},{0,1});std::fesetround(rounding);
  EXPECT_EQ(result.reason,"EXACT_NEAREST_ROUNDING_REQUIRED");EXPECT_FALSE(result.valid);
}

TEST(ExactSupport, MaximumFiniteWeightAndOverflowAreDistinct)
{
  const double maximum=std::numeric_limits<double>::max();const auto p=diagonal(.5);
  const auto finite=e::construct(p,{maximum*.5,1.},{0,1});
  check_certificate(p,{maximum*.5,1.},finite,{Rational(maximum),Rational(1)});
  ASSERT_EQ(finite.weights.size(),2u);
  EXPECT_EQ(finite.weights[0],maximum);
  const auto overflow=e::construct(diagonal(.25),{maximum*.5,1.},{0,1});
  EXPECT_FALSE(overflow.valid);EXPECT_EQ(overflow.reason,"EXACT_WEIGHT_OVERFLOW");
  ASSERT_EQ(overflow.lambda_exact.size(),2u);EXPECT_GT(Rational(overflow.lambda_exact[0]),Rational(maximum));
}

TEST(ExactSupport, IntervalOverflowRejectsAfterExactDataArePreserved)
{
  auto p=diagonal();p.b[0]=std::numeric_limits<double>::max();
  const auto result=e::construct(p,{1.,1.},{0,1});EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.lambda_exact.size(),2u);EXPECT_EQ(result.weights.size(),2u);
  EXPECT_TRUE(std::isnan(result.bound));EXPECT_FALSE(result.reason.empty());
}
}
