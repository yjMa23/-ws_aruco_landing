// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "witness.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <limits>
#include <xmmintrin.h>
namespace q=aruco_precision_landing_cpp::square_root_joint_support_offline;
namespace
{
auto deadline() {return q::Clock::now()+std::chrono::seconds(10);}
q::Problem box(int n)
{
  q::Problem p;p.columns=n;for(int j=0;j<n;++j) {for(int sign:{1,-1}) {
    for(int k=0;k<n;++k) {p.a.push_back(k==j?sign:0.);}p.b.push_back(.5);
  }}return p;
}
TEST(SquareRootNewton,OriginalKktWithBothResidualsAndFactorReuse)
{
  for(int n:{2,7}) {
    q::Matrix g=q::Matrix::Zero(2*n,n);for(int j=0;j<n;++j) {g(2*j,j)=1.;g(2*j+1,j)=-1.;}
    const q::Vector s=q::Vector::Ones(2*n),w=s,rp=q::Vector::Constant(2*n,.3),rd=q::Vector::Constant(n,.2);
    q::NewtonFactor factor(g,s,w,deadline());
    for(double scale:{.1,-.2}) {
      const q::Vector expected=q::Vector::Constant(n,scale),rc=g*expected+rp+g*(rd/2.);
      auto step=factor.solve(rp,rd,rc,deadline());EXPECT_LT((step.x-expected).lpNorm<Eigen::Infinity>(),1e-12);
      EXPECT_LT((g*step.x+step.s+rp).lpNorm<Eigen::Infinity>(),1e-12);
      EXPECT_LT((g.transpose()*step.w+rd).lpNorm<Eigen::Infinity>(),1e-12);
      EXPECT_LT((step.s+step.w+rc).lpNorm<Eigen::Infinity>(),1e-12);
    }
  }
}
TEST(SquareRootNewton,ZeroRatioWrongShapeAndNonfiniteReject)
{
  q::Matrix g=q::Matrix::Identity(2,2);q::Vector s=q::Vector::Ones(2),w=s;
  w[0]=0.;EXPECT_THROW(q::NewtonFactor(g,s,w,deadline()),std::invalid_argument);w=s;
  EXPECT_THROW(q::NewtonFactor(g,s,q::Vector::Ones(1),deadline()),std::invalid_argument);
  g(0,0)=std::numeric_limits<double>::infinity();EXPECT_THROW(q::NewtonFactor(g,s,w,deadline()),std::invalid_argument);
}
TEST(SquareRootNewton,RankFailureAndDeadlineReject)
{
  q::Matrix g=q::Matrix::Zero(4,2);auto s=q::Vector::Ones(4);EXPECT_THROW(q::NewtonFactor(g,s,s,deadline()),std::runtime_error);
  g.topRows(2)=q::Matrix::Identity(2,2);q::NewtonFactor factor(g,s,s,deadline());
  EXPECT_THROW(factor.solve(s,q::Vector::Zero(2),s,q::Clock::now()),std::runtime_error);
  EXPECT_THROW(factor.solve(q::Vector::Zero(1),q::Vector::Zero(2),s,deadline()),std::invalid_argument);
}
TEST(Witness,NoPoolDoesNotInventNonemptyOrLower)
{
  q::WitnessBank bank(box(2));auto result=bank.bound({1.,0.},{.2,0.},deadline());EXPECT_FALSE(result.valid);EXPECT_TRUE(result.numeric_gate);
}
TEST(Witness,PointPoolAndStrictCenterGiveSameOriginalPBounds)
{
  q::WitnessBank bank(box(2));ASSERT_TRUE(bank.offer({.4,0.},deadline()));ASSERT_TRUE(bank.offer({-.4,0.},deadline()));
  EXPECT_EQ(bank.center(),std::vector<double>({0.,0.}));auto result=bank.bound({1.,0.},{.2,0.},deadline());
  ASSERT_TRUE(result.valid);EXPECT_EQ(result.kind,"POINT");EXPECT_NEAR(result.value.lo,.4,1e-14);
}
TEST(Witness,TinyOutsidePointUsesProvedRealConvexCombination)
{
  for(int n:{2,7}) {
    q::WitnessBank bank(box(n));std::vector<double> center(n),raw(n),direction(n);ASSERT_TRUE(bank.offer(center,deadline()));
    raw[0]=std::nextafter(.5,1.);direction[0]=1.;auto result=bank.bound(direction,raw,deadline());
    ASSERT_TRUE(result.valid);ASSERT_EQ(result.kind,"MIX");EXPECT_GT(result.tau,0.);EXPECT_LT(result.tau,1e-10);
    const long double z=(1.L-result.tau)*static_cast<long double>(result.point[0])+result.tau*static_cast<long double>(result.center[0]);
    EXPECT_LE(z,.5L);EXPECT_LE(result.value.lo,.5);EXPECT_GT(result.value.lo,.5-1e-12);
  }
}
TEST(Witness,BoxBoundaryCanRequireExactCenterBranch)
{
  q::Problem p;p.columns=2;q::WitnessBank bank(p);ASSERT_TRUE(bank.offer({1.,0.},deadline()));
  auto result=bank.bound({1.,0.},{std::nextafter(1.,2.),0.},deadline());ASSERT_TRUE(result.valid);EXPECT_EQ(result.kind,"POINT");EXPECT_EQ(result.point[0],1.);
}
TEST(Witness,NumericGateCannotBeBypassedWithGoodCenter)
{
  q::WitnessBank bank(box(2));ASSERT_TRUE(bank.offer({0.,0.},deadline()));auto result=bank.bound({1.,0.},{.5+2e-9,0.},deadline());EXPECT_FALSE(result.valid);EXPECT_FALSE(result.numeric_gate);
}
TEST(Witness,InvalidCenterInputClockAndCapacityReject)
{
  q::WitnessBank bank(box(2));EXPECT_FALSE(bank.offer({.8,0.},deadline()));EXPECT_EQ(bank.size(),0u);
  EXPECT_THROW(bank.bound({1.},{0.,0.},deadline()),std::invalid_argument);
  EXPECT_THROW(bank.offer({0.,0.},q::Clock::now()),std::runtime_error);
  for(int j=0;j<21;++j) {ASSERT_TRUE(bank.offer({(j-10)*.01,0.},deadline()));}
  EXPECT_THROW(bank.offer({.2,.1},deadline()),std::runtime_error);
}
TEST(Witness,MalformedProblemAndNonfiniteRawReject)
{
  auto p=box(2);p.a.pop_back();EXPECT_THROW(q::WitnessBank bank(p),std::invalid_argument);
  q::WitnessBank bank(box(2));ASSERT_TRUE(bank.offer({0.,0.},deadline()));
  EXPECT_FALSE(bank.bound({1.,0.},{std::numeric_limits<double>::quiet_NaN(),0.},deadline()).valid);
}
TEST(Witness,EnvironmentChangeAndEmptyRowsCannotBypassClock)
{
  q::Problem p;p.columns=2;q::WitnessBank bank(p);ASSERT_TRUE(bank.offer({0.,0.},deadline()));
  EXPECT_THROW(q::strict_point(p,{0.,0.},q::Clock::now()),std::runtime_error);
  const int original=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(bank.offer({0.,0.},deadline()),std::runtime_error);
  EXPECT_THROW(bank.bound({1.,0.},{0.,0.},deadline()),std::runtime_error);
  EXPECT_THROW(q::strict_point(p,{0.,0.},deadline()),std::runtime_error);
  ASSERT_EQ(std::fesetround(original),0);EXPECT_TRUE(bank.bound({1.,0.},{0.,0.},deadline()).valid);
}
TEST(SquareRootNewton,SseRoundingChangeWithUnchangedX87Rejects)
{
  q::Matrix g=q::Matrix::Identity(2,2);const q::Vector s=q::Vector::Ones(2);
  q::NewtonFactor factor(g,s,s,deadline());q::WitnessBank bank(box(2));ASSERT_TRUE(bank.offer({0.,0.},deadline()));
  const unsigned original=_mm_getcsr();_mm_setcsr((original&~0x6000u)|0x4000u);
  EXPECT_EQ(std::fegetround(),FE_TONEAREST);
  EXPECT_THROW(q::NewtonFactor(g,s,s,deadline()),std::runtime_error);
  EXPECT_THROW(factor.solve(s,q::Vector::Zero(2),s,deadline()),std::runtime_error);
  EXPECT_THROW(bank.bound({1.,0.},{0.,0.},deadline()),std::runtime_error);
  EXPECT_THROW(bank.offer({0.,0.},deadline()),std::runtime_error);
  EXPECT_THROW(q::strict_point(box(2),{0.,0.},deadline()),std::runtime_error);
  _mm_setcsr(original);
}
}
