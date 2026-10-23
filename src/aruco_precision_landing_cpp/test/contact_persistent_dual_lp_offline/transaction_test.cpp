// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 同现有stream_test，只在测试TU直接检查内部拒绝门，不开放生产故障配置。
#include "transaction.cpp"
#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp::persistent_dual_lp_offline
{
namespace
{
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(2);}
Problem square() {return {2,{2.,0.,-1.,0.,0.,4.,0.,-2.},{1.,.75,3.,1.}};}
void upper(const Result & r,double expected)
{
  ASSERT_TRUE(r.valid)<<r.reason;EXPECT_GE(r.certificate.upper.hi,expected);
  EXPECT_LT(r.certificate.upper.hi,expected+1e-12);
  EXPECT_TRUE(strict_weights(r.weights,r.weights.size()));
}
TEST(PersistentDualLP,OriginalUnitsPositiveNegativeAndChangedDirection)
{
  Transaction t;EXPECT_EQ(t.synchronize(square(),1,"coordinates",deadline()).operation,"REBUILD");
  const std::vector<std::vector<double>> qs{{1.,0.},{-1.,0.},{0.,1.},{0.,-1.},{1.,0.}};
  const std::vector<double> optima{.5,.75,.75,.5,.5};
  for(std::size_t i=0;i<qs.size();++i) {
    const auto r=t.support(qs[i],1,deadline());upper(r,optima[i]);EXPECT_TRUE(r.native_called);
    EXPECT_EQ(r.revision,1U);EXPECT_EQ(r.status,0);EXPECT_LE(r.iterations,100);
    EXPECT_TRUE(numeric_feasible(square(),r.primal));EXPECT_EQ(r.weights.size(),8U);
    EXPECT_EQ(r.library_to_canonical,(std::vector<int>{0,1,2,3,4,5,6,7}));
    EXPECT_FALSE(r.basis.empty());EXPECT_LE(r.basis_rows.size(),2U);
    std::vector<int> physical;
    for(int j=1;j<=2;++j) {const int variable=std::abs(r.basis[j]);
      if(variable>2) {physical.push_back(r.library_to_canonical.at(variable-3));}}
    EXPECT_EQ(r.basis_rows,physical);
  }
  const auto corner=t.support({1.,1.},1,deadline());upper(corner,1.25);EXPECT_EQ(corner.basis_rows.size(),2U);
}
TEST(PersistentDualLP,RepeatedSolveHasFreshCounterAndIndependentOwnedResult)
{
  Transaction t;t.synchronize(square(),0,"c",deadline());
  const auto first=t.support({1.,0.},0,deadline());const auto saved=first.weights;
  const auto second=t.support({1.,0.},0,deadline());upper(first,.5);upper(second,.5);
  EXPECT_GT(first.iterations,0);EXPECT_EQ(second.iterations,0);EXPECT_EQ(first.weights,saved);
}
TEST(PersistentDualLP,ActualBUpdateChangesObjectiveWithoutChangingA)
{
  auto p=square();Transaction t;t.synchronize(p,1,"c",deadline());upper(t.support({1.,0.},1,deadline()),.5);
  p.b[0]=.5;EXPECT_EQ(t.synchronize(p,2,"c",deadline()).operation,"SAME_A");
  upper(t.support({1.,0.},2,deadline()),.25);
}
TEST(PersistentDualLP,AppendedPhysicalStaysAfterBoxesAndBothModelsUpdate)
{
  auto p=square();Transaction t;t.synchronize(p,1,"c",deadline());
  upper(t.support({0.,1.},1,deadline()),.75);ASSERT_TRUE(t.phase(1,deadline()).valid);
  p.a.insert(p.a.end(),{0.,1.});p.b.push_back(.25);
  const auto u=t.synchronize(p,2,"c",deadline());EXPECT_EQ(u.operation,"APPEND");EXPECT_EQ(u.appended_rows,1U);
  const auto r=t.support({0.,1.},2,deadline());upper(r,.25);
  EXPECT_EQ(r.library_to_canonical,(std::vector<int>{0,1,2,3,5,6,7,8,4}));
  ASSERT_EQ(r.weights.size(),9U);EXPECT_GT(r.weights[4],0.);EXPECT_GT(r.library_weights.back(),0.);
  const auto phase=t.phase(2,deadline());ASSERT_TRUE(phase.valid)<<phase.reason;EXPECT_EQ(phase.certificate.state,1);
}
TEST(PersistentDualLP,ExistingAOrCoordinatesOrShorterRowsRebuild)
{
  auto p=square();Transaction t;t.synchronize(p,1,"c",deadline());upper(t.support({1.,0.},1,deadline()),.5);
  p.a[0]=4.;EXPECT_EQ(t.synchronize(p,2,"c",deadline()).operation,"REBUILD");upper(t.support({1.,0.},2,deadline()),.25);
  EXPECT_EQ(t.synchronize(p,3,"new reference",deadline()).operation,"REBUILD");upper(t.support({1.,0.},3,deadline()),.25);
  p.a.resize(2);p.b.resize(1);EXPECT_EQ(t.synchronize(p,4,"new reference",deadline()).operation,"REBUILD");
  upper(t.support({-1.,0.},4,deadline()),1.);
}
TEST(PersistentDualLP,EvenSignedZeroAChangeRebuilds)
{
  auto p=square();Transaction t;t.synchronize(p,1,"c",deadline());upper(t.support({1.,0.},1,deadline()),.5);
  p.a[1]=-0.;EXPECT_EQ(t.synchronize(p,2,"c",deadline()).operation,"REBUILD");
}
TEST(PersistentDualLP,OwnsInputAndZeroDoesNotClaimNonemptyOrCallNative)
{
  auto p=square();Transaction t;t.synchronize(p,1,"c",deadline());p.b[0]=-100.;
  const auto zero=t.support({0.,-0.},1,deadline());ASSERT_TRUE(zero.valid);EXPECT_FALSE(zero.native_called);
  EXPECT_EQ(zero.reason,"ZERO_DIRECTION");EXPECT_EQ(zero.certificate.upper.hi,0.);EXPECT_EQ(zero.certificate.state,0);
  EXPECT_TRUE(zero.primal.empty());EXPECT_TRUE(zero.library_weights.empty());EXPECT_EQ(zero.weights,std::vector<double>(8,0.));
  upper(t.support({1.,0.},1,deadline()),.5);
}
TEST(PersistentDualLP,SevenDimensionsAndDimensionChange)
{
  Transaction t;t.synchronize(square(),1,"c",deadline());upper(t.support({1.,0.},1,deadline()),.5);
  Problem p{7,{}, {}};for(int j=0;j<7;++j) {for(int sign:{1,-1}) {
    for(int k=0;k<7;++k) {p.a.push_back(k==j?2.*sign:0.);}p.b.push_back(.5);
  }}
  EXPECT_EQ(t.synchronize(p,2,"c",deadline()).operation,"REBUILD");
  const std::vector<double> q{1.,-2.,3.,-4.,5.,-6.,7.};upper(t.support(q,2,deadline()),7.);
  const auto r=t.phase(2,deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_EQ(r.certificate.state,1);
}
TEST(PersistentDualLP,PhaseEmptyAndUnknownAreDistinct)
{
  Transaction t;t.synchronize({2,{1.,0.,-1.,0.},{-.25,-.25}},1,"c",deadline());
  const auto empty=t.phase(1,deadline());ASSERT_TRUE(empty.valid)<<empty.reason;
  EXPECT_EQ(empty.certificate.state,-1);EXPECT_TRUE(empty.certificate.has_phase_lower);
  EXPECT_GT(empty.certificate.phase_lower.lo,1e-10);EXPECT_LE(empty.certificate.phase_lower.lo,.25);
  t.synchronize({2,{1.,0.,-1.,0.},{0.,0.}},2,"c",deadline());
  const auto unknown=t.phase(2,deadline());EXPECT_FALSE(unknown.valid);EXPECT_EQ(unknown.reason,"PHASE_UNKNOWN");
  EXPECT_EQ(unknown.certificate.state,0);EXPECT_FALSE(t.support({1.,0.},2,deadline()).valid);
}
TEST(PersistentDualLP,PhasePhysicalSumUsesMappingAfterAppend)
{
  Problem p{2,{1.,0.,-1.,0.},{.25,.5}};Transaction t;t.synchronize(p,1,"c",deadline());
  ASSERT_EQ(t.phase(1,deadline()).certificate.state,1);
  p.a.insert(p.a.end(),{1.,0.});p.b.push_back(-.75);t.synchronize(p,2,"c",deadline());
  const auto r=t.phase(2,deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_EQ(r.certificate.state,-1);
  EXPECT_EQ(r.library_to_canonical,(std::vector<int>{0,1,3,4,5,6,2}));EXPECT_GT(r.weights[2],0.);
  EXPECT_LE(r.certificate.physical_sum.lo,1.);EXPECT_GE(r.certificate.physical_sum.hi,1.);
  EXPECT_LT(r.library_weights[0]+r.library_weights[1]+r.library_weights[2],.75);
}
TEST(PersistentDualLP,RawNegativeMicroNegativeNonfiniteAndShapeAreRefused)
{
  const auto p=square();std::vector<double> w(8,0.);w[0]=.5;
  EXPECT_NO_THROW(certify(p,w,{.5,0.},{1.,0.},false));
  for(double x:{-1.,-1e-300,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    auto bad=w;bad[1]=x;EXPECT_THROW(certify(p,bad,{.5,0.},{1.,0.},false),std::runtime_error);
  }
  w.pop_back();EXPECT_THROW(certify(p,w,{.5,0.},{1.,0.},false),std::runtime_error);
}
TEST(PersistentDualLP,ResidualUsesOriginalRowsAndCannotUseSolverObjective)
{
  const auto p=square();std::vector<double> w(8,0.);w[0]=.4;
  const auto c=certify(p,w,{}, {1.,0.},false);EXPECT_GE(c.upper.hi,.6);EXPECT_LT(c.upper.hi,.6+1e-12);
  auto changed=p;changed.b[0]=2.;EXPECT_GT(certify(changed,w,{}, {1.,0.},false).upper.hi,c.upper.hi+.3);
}
TEST(PersistentDualLP,StrictPointNeverUsesNumericTolerance)
{
  const Problem p{2,{1.,0.},{0.}};EXPECT_TRUE(numeric_feasible(p,{5e-10,0.}));
  EXPECT_FALSE(strict_point(p,{5e-10,0.}));EXPECT_FALSE(strict_point(p,{0.,0.}));
  EXPECT_TRUE(strict_point(p,{-.1,0.}));EXPECT_FALSE(strict_point(p,{-1.1,0.}));
}
TEST(PersistentDualLP,FullNumericPointAndOverflowAreRefused)
{
  EXPECT_FALSE(numeric_feasible(square(),{.6,0.}));EXPECT_FALSE(numeric_feasible(square(),{0.,1.1}));
  EXPECT_FALSE(numeric_feasible(square(),{0.}));
  EXPECT_FALSE(numeric_feasible(square(),{0.,std::numeric_limits<double>::infinity()}));
  EXPECT_FALSE(numeric_feasible({2,{1e308,1e308},{0.}},{1.,1.}));
  EXPECT_THROW(certify({2,{1e308,1e308},{1e308}},{1e308,0.,0.,0.,0.},{},{1.,0.},false),std::runtime_error);
}
TEST(PersistentDualLP,PhaseZeroPhysicalSumCannotCertifyEmpty)
{
  const auto c=certify({2,{1.,0.},{-.5}},{0.,1.,0.,0.,0.},{0.,0.,0.},{},true);
  EXPECT_FALSE(c.has_phase_lower);EXPECT_EQ(c.state,0);EXPECT_LE(c.physical_sum.lo,0.);
}
TEST(PersistentDualLP,StaleQueriesInvalidateAndRequireHigherRevisionRecovery)
{
  Transaction t;t.synchronize(square(),2,"c",deadline());
  EXPECT_FALSE(t.support({1.,0.},1,deadline()).valid);EXPECT_FALSE(t.support({1.,0.},2,deadline()).valid);
  EXPECT_EQ(t.synchronize(square(),3,"c",deadline()).operation,"REBUILD");upper(t.support({1.,0.},3,deadline()),.5);
}
TEST(PersistentDualLP,OutOfOrderSynchronizationDoesNotLeaveUsableOldState)
{
  Transaction t;t.synchronize(square(),2,"c",deadline());upper(t.support({1.,0.},2,deadline()),.5);
  EXPECT_THROW(t.synchronize(square(),2,"c",deadline()),std::invalid_argument);
  EXPECT_FALSE(t.support({1.,0.},2,deadline()).valid);
  t.synchronize(square(),3,"c",deadline());upper(t.support({1.,0.},3,deadline()),.5);
}
TEST(PersistentDualLP,ExpiredUpdateQueryAndZeroRejectBeforeNative)
{
  Transaction t;const auto past=Clock::now()-std::chrono::seconds(1);
  EXPECT_THROW(t.synchronize(square(),1,"c",past),std::runtime_error);
  t.synchronize(square(),2,"c",deadline());const auto r=t.support({1.,0.},2,past);
  EXPECT_FALSE(r.valid);EXPECT_FALSE(r.native_called);EXPECT_TRUE(r.deadline);
  t.synchronize(square(),3,"c",deadline());EXPECT_FALSE(t.support({0.,0.},3,past).valid);
}
TEST(PersistentDualLP,PostDeadlineAndSolverStatusBudgetCallbackGuards)
{
  Result r;r.status=OPTIMAL;r.iterations=1;EXPECT_TRUE(admission(r,deadline()));
  EXPECT_FALSE(admission(r,Clock::now()));
  for(int status:{1,2,6,-1}) {r.status=status;EXPECT_FALSE(admission(r,deadline()));}
  r.status=OPTIMAL;for(long long i:{-1,101}) {r.iterations=i;EXPECT_FALSE(admission(r,deadline()));}
  r.iterations=1;r.budget=true;EXPECT_FALSE(admission(r,deadline()));r.budget=false;
  r.deadline=true;EXPECT_FALSE(admission(r,deadline()));r.deadline=false;r.callback_error=true;EXPECT_FALSE(admission(r,deadline()));
}
TEST(PersistentDualLP,ActualSolveFailureThenHigherRevisionRebuilds)
{
  Transaction t;t.synchronize({2,{1.,0.,-1.,0.},{-.25,-.25}},1,"c",deadline());
  const auto failed=t.support({1.,0.},1,deadline());EXPECT_FALSE(failed.valid);EXPECT_TRUE(failed.native_called);
  EXPECT_NE(failed.status,OPTIMAL);EXPECT_FALSE(t.support({1.,0.},1,deadline()).valid);
  EXPECT_EQ(t.synchronize(square(),2,"c",deadline()).operation,"REBUILD");upper(t.support({1.,0.},2,deadline()),.5);
}
TEST(PersistentDualLP,AbortDeadlineIsStickyWithoutCrossABIThrow)
{
  std::unique_ptr<lprec,decltype(&delete_lp)> lp(make_lp(0,0),delete_lp);ASSERT_TRUE(lp);
  Abort c{Clock::now()-std::chrono::seconds(1)};
  EXPECT_EQ(abort_callback(lp.get(),&c),1);EXPECT_TRUE(c.late);
  c.deadline=deadline();EXPECT_EQ(abort_callback(lp.get(),&c),1);EXPECT_TRUE(c.late);EXPECT_FALSE(c.error);
}
TEST(PersistentDualLP,InvalidProblemDirectionAndRoundingFailClosed)
{
  Transaction t;
  for(const Problem & p:std::vector<Problem>{{},{1,{1.},{0.}},{2,{1.},{0.}},
      {2,{1.,0.},{std::numeric_limits<double>::infinity()}},{2,std::vector<double>(4098,0.),std::vector<double>(2049,1.)}}) {
    EXPECT_THROW(t.synchronize(p,1,"c",deadline()),std::invalid_argument);
  }
  EXPECT_THROW(t.synchronize(square(),1,"",deadline()),std::invalid_argument);
  for(const auto & q:std::vector<std::vector<double>>{{1.},{1.,std::numeric_limits<double>::quiet_NaN()}}) {
    static std::uint64_t revision=2;t.synchronize(square(),revision,"c",deadline());
    const auto r=t.support(q,revision++,deadline());EXPECT_FALSE(r.valid);EXPECT_FALSE(r.native_called);
  }
  const int old=std::fegetround();std::fesetround(FE_UPWARD);
  EXPECT_THROW(validate(square()),std::invalid_argument);std::fesetround(old);
}
TEST(PersistentDualLP,ProfileChangesAreRejectedWithoutSolving)
{
  std::unique_ptr<lprec,decltype(&delete_lp)> lp(make_lp(0,0),delete_lp);ASSERT_TRUE(lp);
  EXPECT_NO_THROW(profile(lp.get(),false));set_epsb(lp.get(),1e-6);
  EXPECT_THROW(profile(lp.get(),false),std::runtime_error);
}
}
}
