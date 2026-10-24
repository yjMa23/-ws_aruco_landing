// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "purify.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <xmmintrin.h>
namespace p=aruco_precision_landing_cpp::positive_dual_offline;
namespace native=aruco_precision_landing_cpp::native_support_offline;
namespace
{
p::Problem problem(int n)
{
  p::Problem out;out.columns=n;for(int j=0;j<n;++j) {for(int sign:{1,-1}) {for(int k=0;k<n;++k) {out.a.push_back(j==k?sign:0.);}out.b.push_back(1.);}}
  for(int row=0;row<n+2;++row) {double b=0.;for(int j=0;j<n;++j) {const double a=((row+2*j)%5-2)*.25;out.a.push_back(a);b+=std::abs(a);}out.b.push_back(b);}
  return out;
}
std::vector<double> direction(const p::Problem & model,const std::vector<double> & dual)
{std::vector<double> q(model.columns);for(std::size_t row=0;row<dual.size();++row) {for(int j=0;j<model.columns;++j) {q[j]+=dual[row]*model.a[row*model.columns+j];}}return q;}
p::Clock::time_point deadline() {return p::Clock::now()+std::chrono::seconds(2);}
}
TEST(PositiveDual,NonnegativeEliminationPreservesBoundOnUnitBox)
{
  const auto model=problem(2);std::vector<double> dual(model.b.size());for(std::size_t j=0;j<dual.size();++j) {dual[j]=.1*(j+1);}const auto original=dual,q=direction(model,dual);
  const auto r=p::purify(model,q,dual,native::certify(model,dual,q,false),deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_TRUE(r.tight)<<r.upper;EXPECT_LE(r.rows.size(),2u);EXPECT_EQ(dual,original);
  for(double w:r.weights) {EXPECT_GT(w,0.);}double optimum=0.;for(double x:q) {optimum+=std::abs(x);}EXPECT_GE(r.upper+1e-12,optimum);EXPECT_GT(r.steps,0);
}
TEST(PositiveDual,SevenDimensionsKeepAtMostSevenOriginalRows)
{
  const auto model=problem(7);std::vector<double> dual(model.b.size());for(std::size_t j=0;j<dual.size();++j) {dual[j]=.03*(j%7+1);}const auto q=direction(model,dual);
  const auto r=p::purify(model,q,dual,native::certify(model,dual,q,false),deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_TRUE(r.tight);EXPECT_LE(r.rows.size(),7u);EXPECT_EQ(r.residual.size(),7u);
  double maximum=0.;for(int corner=0;corner<128;++corner) {double value=0.;for(int j=0;j<7;++j) {value+=q[j]*((corner>>j)&1?1.:-1.);}maximum=std::max(maximum,value);}EXPECT_GE(r.upper+1e-12,maximum);
}
TEST(PositiveDual,AlreadySparseDoesNotChangeOriginalWeights)
{
  const auto model=problem(2);std::vector<double> dual(model.b.size());dual[0]=.5;dual[2]=.25;const auto q=direction(model,dual);const auto r=p::purify(model,q,dual,native::certify(model,dual,q,false),deadline());
  ASSERT_TRUE(r.valid);EXPECT_TRUE(r.tight);EXPECT_EQ(r.steps,0);EXPECT_EQ(r.rows,std::vector<int>({0,2}));EXPECT_EQ(r.weights,std::vector<double>({.5,.25}));
}
TEST(PositiveDual,NegativeInputIsRejectedWithoutClipping)
{
  const auto model=problem(2);std::vector<double> dual(model.b.size(),.1);dual[0]=-1e-30;const auto r=p::purify(model,{0.,0.},dual,1.,deadline());EXPECT_FALSE(r.valid);EXPECT_EQ(r.reason,"NEGATIVE_INPUT_DUAL");EXPECT_EQ(dual[0],-1e-30);
}
TEST(PositiveDual,InvalidShapesAndNonfiniteInputsCannotQualify)
{
  const auto model=problem(2);const std::vector<double> dual(model.b.size(),.1);
  EXPECT_FALSE(p::purify(model,{0.},dual,1.,deadline()).valid);EXPECT_FALSE(p::purify(model,{0.,NAN},dual,1.,deadline()).valid);EXPECT_FALSE(p::purify(model,{0.,0.},{.1},1.,deadline()).valid);
  EXPECT_FALSE(p::purify(model,{0.,0.},dual,INFINITY,deadline()).valid);
}
TEST(PositiveDual,RankDeficiencyRemainsExplicitFailure)
{
  const p::Problem model{2,{1.,0.,-1.,0.,2.,0.},{1.,1.,2.}};const auto r=p::purify(model,{1.,0.},{1.,1.,1.},5.,deadline());EXPECT_FALSE(r.valid);EXPECT_EQ(r.reason,"NO_FULL_RANK_BASIS");
}
TEST(PositiveDual,ZeroObjectiveAndZeroDualGiveSafeEmptyCertificate)
{
  const auto r=p::purify({2,{},{}},{0.,0.},{},0.,deadline());ASSERT_TRUE(r.valid);EXPECT_TRUE(r.tight);EXPECT_TRUE(r.rows.empty());EXPECT_GE(r.upper,0.);
}
TEST(PositiveDual,DenormalStepDoesNotGenerateNegativeWeights)
{
  const auto model=problem(2);const std::vector<double> dual(model.b.size(),std::numeric_limits<double>::denorm_min());const auto r=p::purify(model,{0.,0.},dual,1e-300,deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_GT(r.zero_steps,0);for(double w:r.weights) {EXPECT_GE(w,0.);}
}
TEST(PositiveDual,DeadlineAndFloatingControlRemainHardFailures)
{
  const auto model=problem(2);const std::vector<double> dual(model.b.size(),.1);EXPECT_FALSE(p::purify(model,{0.,0.},dual,1.,p::Clock::now()).valid);
  const int rounding=std::fegetround();std::fesetround(FE_UPWARD);const auto a=p::purify(model,{0.,0.},dual,1.,deadline());std::fesetround(rounding);EXPECT_FALSE(a.valid);EXPECT_EQ(a.reason,"ROUNDING_ENVIRONMENT");
  const auto saved=_mm_getcsr();_mm_setcsr(saved|0x8000);const auto b=p::purify(model,{0.,0.},dual,1.,deadline());_mm_setcsr(saved);EXPECT_FALSE(b.valid);EXPECT_EQ(b.reason,"ROUNDING_ENVIRONMENT");
}
TEST(PositiveDual,OverflowCannotProduceValidBound)
{
  const p::Problem model{2,{1.,0.,0.,1.},{1e308,1e308}};const auto r=p::purify(model,{1.,1.},{1e308,1e308},1e308,deadline());EXPECT_FALSE(r.valid);EXPECT_FALSE(r.tight);
}
TEST(PositiveDual,EqualRatioAndRedundantFacesRemainFinite)
{
  const p::Problem model{2,{1.,0.,0.,1.,-1.,-1.,-1.,0.,0.,-1.},{1.,1.,2.,1.,1.}};const std::vector<double> dual{1.,1.,1.,1.,1.};const auto q=direction(model,dual);
  const auto r=p::purify(model,q,dual,native::certify(model,dual,q,false),deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_TRUE(r.tight);EXPECT_LE(r.rows.size(),2u);EXPECT_TRUE(std::isfinite(r.erased_weight_max));
}
