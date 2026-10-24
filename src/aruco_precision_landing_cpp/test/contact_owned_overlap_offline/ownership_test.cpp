// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_physical_interpolation_offline/physical.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <xmmintrin.h>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace d=aruco_precision_landing_cpp::demand_witness_offline;
namespace q=aruco_precision_landing_cpp::physical_interpolation_offline;
namespace
{
using Models=std::vector<r::Model>;
r::Clock::time_point end() {return r::Clock::now()+std::chrono::seconds(1);}
Models models() {return {{7,2,1,{2,{1.,0.,-1.,0.},{.2,.3}}}};}
r::Oracle oracle(double maximum=.2,double weight=1.)
{r::Oracle o;o.admitted=true;o.weights={weight,0.,0.,0.,0.,0.};o.point={r::Interval(maximum),r::Interval(0.)};return o;}
/** @brief 在合成完整P上核对所有权切换不改变认证和严格来源，无GT/控制副作用。 */
r::Result solve(r::Frame & frame,std::uint64_t revision=1,double now=1.,double maximum=.2,double weight=1.)
{return frame.solve(0,{{0,revision,{1.,0.},r::Interval(0.)}},[&](int){return oracle(maximum,weight);},now,end(),{},true,false,true);}
}
TEST(OwnedOverlap,DefaultFrameStillOwnsACopyAfterCallerMutation)
{
  auto m=models();r::Frame f;f.synchronize(1,1.,1.,1.05,m);m[0].problem.a[0]=NAN;const auto out=solve(f);EXPECT_TRUE(out.tight);EXPECT_NEAR(out.upper,.2,1e-12);
}
TEST(OwnedOverlap,DefaultBackendStillOwnsACopyAfterCallerMutation)
{
  auto m=models();d::Backend b(m);m[0].problem.a[0]=NAN;const auto out=b.upper(0,{1.,0.},end());EXPECT_TRUE(out.oracle.admitted)<<out.reason;
}
TEST(OwnedOverlap,FrameAliasingLeaseKeepsWholeConstOwnerAliveAndReleasesOnNewGeneration)
{
  struct Owner {Models models;};auto owner=std::make_shared<const Owner>(Owner{models()});std::weak_ptr<const Owner> weak=owner;
  auto lease=std::shared_ptr<const Models>(owner,&owner->models);r::Frame f;f.synchronize(1,1.,1.,1.05,*lease,lease);lease.reset();owner.reset();ASSERT_FALSE(weak.expired());EXPECT_TRUE(solve(f).tight);
  const auto replacement=models();f.synchronize(2,1.01,1.01,1.06,replacement);EXPECT_TRUE(weak.expired());EXPECT_TRUE(f.families().empty());
}
TEST(OwnedOverlap,BackendLeaseKeepsSnapshotAliveUntilBackendDestruction)
{
  auto m=std::make_shared<const Models>(models());std::weak_ptr<const Models> weak=m;auto b=std::make_unique<d::Backend>(*m,d::ExistingQuery{},m);m.reset();ASSERT_FALSE(weak.expired());EXPECT_TRUE(b->upper(0,{1.,0.},end()).oracle.admitted);b.reset();EXPECT_TRUE(weak.expired());
}
TEST(OwnedOverlap,EqualButDifferentSnapshotCannotImpersonateCurrentModels)
{
  auto m=std::make_shared<const Models>(models()),other=std::make_shared<const Models>(*m);r::Frame f;
  EXPECT_THROW(f.synchronize(1,1.,1.,1.05,*m,other),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(d::Backend(*m,d::ExistingQuery{},other),std::invalid_argument);
}
TEST(OwnedOverlap,AliasingPointerWithoutOwnershipControlBlockIsRejected)
{
  auto m=models();std::shared_ptr<const Models> borrowed(std::shared_ptr<const Models>{},&m);ASSERT_EQ(borrowed.use_count(),0);r::Frame f;
  EXPECT_THROW(f.synchronize(1,1.,1.,1.05,m,borrowed),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(d::Backend(m,d::ExistingQuery{},borrowed),std::invalid_argument);
  q::Axis a;a.models=models();std::shared_ptr<const Models> naked(std::shared_ptr<const Models>{},&a.models);const auto out=q::solve(a,1,r::Clock::now(),end(),{},q::SupportExecution::CompletedFamily,naked);EXPECT_FALSE(out.complete);EXPECT_EQ(out.upper_calls,0);
}
TEST(OwnedOverlap,NewOwnedGenerationClearsOldFactorsPointsAndSnapshotIdentity)
{
  r::Frame f;auto m=std::make_shared<const Models>(models());std::weak_ptr<const Models> weak=m;f.synchronize(1,1.,1.,1.05,*m,m);EXPECT_TRUE(solve(f).tight);m.reset();
  auto changed=models();changed[0].revision=2;changed[0].problem.a={2.,0.,-2.,0.};changed[0].problem.b={.8,.6};auto next=std::make_shared<const Models>(std::move(changed));f.synchronize(2,1.01,1.01,1.06,*next,next);
  EXPECT_TRUE(weak.expired());EXPECT_TRUE(f.families().empty());const auto out=solve(f,2,1.01,.4,.5);EXPECT_TRUE(out.tight);EXPECT_NEAR(out.upper,.4,1e-12);
}
TEST(OwnedOverlap,OwnedFrameRejectsWrongRevisionAndLocksQualification)
{
  auto m=std::make_shared<const Models>(models());r::Frame f;f.synchronize(1,1.,1.,1.05,*m,m);EXPECT_THROW(solve(f,2),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(solve(f),std::runtime_error);
}
TEST(OwnedOverlap,OwnedFrameRejectsNonfiniteAndStaleOrOutOfOrderInput)
{
  auto invalid=models();invalid[0].problem.b[0]=NAN;auto bad=std::make_shared<const Models>(std::move(invalid));r::Frame f;EXPECT_THROW(f.synchronize(1,1.,1.,1.05,*bad,bad),std::runtime_error);EXPECT_FALSE(f.valid());
  auto m=std::make_shared<const Models>(models());f.synchronize(2,1.01,1.01,1.06,*m,m);EXPECT_THROW(solve(f,1,1.1),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(f.synchronize(3,1.,1.02,1.07,*m,m),std::runtime_error);
}
TEST(OwnedOverlap,OwnedDeadlineAndFtzStillFailClosed)
{
  auto m=std::make_shared<const Models>(models());r::Frame f;f.synchronize(1,1.,1.,1.05,*m,m);EXPECT_THROW(f.solve(0,{{0,1,{1.,0.},r::Interval(0.)}},[](int){return oracle();},1.,r::Clock::now()),std::runtime_error);EXPECT_FALSE(f.valid());
  const auto csr=_mm_getcsr();_mm_setcsr(csr|0x8040);EXPECT_THROW(f.synchronize(2,1.01,1.01,1.06,*m,m),std::runtime_error);_mm_setcsr(csr);
}
TEST(OwnedOverlap,OwnedBackendTimeoutAndFailedSolverAreNotRetried)
{
  auto m=std::make_shared<const Models>(models());d::Backend late(*m,{},m);EXPECT_FALSE(late.upper(0,{1.,0.},r::Clock::now()).oracle.admitted);EXPECT_EQ(late.upper(0,{1.,0.},end()).reason,"BACKEND_INVALID");
  Models v={{7,2,1,{2,{1.,0.,-1.,0.,1.,0.,-1.,0.,0.,1.,0.,-1.},{.2,.3,1.,1.,1.,1.}}}};auto full=std::make_shared<const Models>(std::move(v));int calls=0;
  d::Backend failed(*full,[&](int,const std::vector<double>&){++calls;d::ExistingUpper u;u.initial_rows=u.physical_rows=2;u.raw.fallback.backend_attempted=true;u.raw.fallback.backend.valid=false;return u;},full);
  const auto out=failed.upper(0,{1.,0.},end());EXPECT_FALSE(out.oracle.admitted);EXPECT_EQ(out.reason,"ORIGINAL_BACKEND_FAILURE");EXPECT_FALSE(failed.upper(0,{1.,0.},end()).oracle.admitted);EXPECT_EQ(calls,1);
}
TEST(OwnedOverlap,PhysicalOwnerRejectsWrongOwnedIdentityBeforeAnyQuery)
{
  q::Axis a;a.models=models();auto wrong=std::make_shared<const Models>(a.models);const auto out=q::solve(a,1,r::Clock::now(),end(),{},q::SupportExecution::CompletedFamily,wrong);EXPECT_FALSE(out.complete);EXPECT_EQ(out.upper_calls,0);EXPECT_NE(out.journal.find("OWNED_CURRENT_AXIS_IDENTITY"),std::string::npos);
}
TEST(OwnedOverlap,SevenDimensionalOwnedFrameAndBackendKeepFullCertificates)
{
  r::Problem p;p.columns=7;p.a.assign(49,0.);p.b.assign(7,.2);for(int k=0;k<7;++k) {p.a[k*7+k]=1.;}auto m=std::make_shared<const Models>(Models{{7,2,1,p}});r::Frame f;f.synchronize(1,1.,1.,1.05,*m,m);std::vector<double> direction(7,0.);direction[0]=1.;
  const auto out=f.solve(0,{{0,1,direction,r::Interval(0.)}},[](int){r::Oracle o;o.admitted=true;o.weights.assign(21,0.);o.weights[0]=1.;o.point.assign(7,r::Interval(0.));o.point[0]=r::Interval(.2);return o;},1.,end());EXPECT_TRUE(out.tight);EXPECT_NEAR(out.upper,.2,1e-12);
  d::Backend b(*m,{},m);const auto upper=b.upper(0,direction,end());ASSERT_TRUE(upper.oracle.admitted)<<upper.reason;const auto lower=b.lower(0,direction,end());EXPECT_TRUE(lower.admitted)<<lower.reason;EXPECT_EQ(lower.point.size(),7U);
}
