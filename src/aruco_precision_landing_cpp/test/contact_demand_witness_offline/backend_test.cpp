// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "backend.hpp"
#include <gtest/gtest.h>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
namespace
{
std::vector<Model> models() {return {{0,0,0,{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{.25,1.,.5,.5}}}};}
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(2);}
}
TEST(DemandBackend,UpperDoesNotPayForAStrictPoint)
{
  Backend b(models());const auto u=b.upper(0,{1.,0.},deadline());ASSERT_TRUE(u.oracle.admitted)<<u.reason;
  EXPECT_TRUE(u.oracle.point.empty());EXPECT_EQ(u.oracle.weights.size(),8U);for(double w:u.oracle.weights) {EXPECT_GE(w,0.);}
  const auto l=b.lower(0,{1.,0.},deadline());EXPECT_TRUE(l.admitted)<<l.reason;EXPECT_EQ(l.point.size(),2U);
}
TEST(DemandBackend,LowerCannotBorrowDifferentDirection)
{
  Backend b(models());ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);EXPECT_FALSE(b.lower(0,{-1.,0.},deadline()).admitted);
  EXPECT_FALSE(b.upper(0,{1.,0.},deadline()).oracle.admitted);
}
TEST(DemandBackend,NoLowerBeforeActualDiscovery)
{
  Backend b(models());EXPECT_FALSE(b.lower(0,{1.,0.},deadline()).admitted);
}
TEST(DemandBackend,ZeroSupportDoesNotProveNonempty)
{
  Backend b(models());const auto u=b.upper(0,{0.,0.},deadline());ASSERT_TRUE(u.oracle.admitted);EXPECT_TRUE(u.oracle.point.empty());
  const auto l=b.lower(0,{0.,0.},deadline());EXPECT_TRUE(l.admitted)<<l.reason;EXPECT_TRUE(l.phase_called);EXPECT_EQ(l.phase.status,0);
}
TEST(DemandBackend,DeadlineFailureIsLatched)
{
  Backend b(models());EXPECT_FALSE(b.upper(0,{1.,0.},Clock::now()).oracle.admitted);EXPECT_FALSE(b.upper(0,{1.,0.},deadline()).oracle.admitted);
}
TEST(DemandBackend,NonfiniteCannotProduceAUsableUpper)
{
  Backend b(models());EXPECT_FALSE(b.upper(0,{std::numeric_limits<double>::infinity(),0.},deadline()).oracle.admitted);
}
namespace
{
std::vector<Model> box_models(bool halfspace=false)
{
  Problem p{2,{}, {}};if(halfspace) {p.a={1.,0.};p.b={0.};}
  p.a.insert(p.a.end(),{1.,0.,-1.,0.,0.,1.,0.,-1.});p.b.insert(p.b.end(),4,1.);return {{0,0,0,p}};
}
ExistingUpper proposals(const std::vector<double> & q,std::vector<double> slot,std::vector<double> fallback,
  std::vector<double> native,bool attempted=true,bool halfspace=false)
{
  ExistingUpper x;x.initial_rows=x.physical_rows=halfspace?1:0;x.numeric=std::move(slot);x.raw.fallback.primal=std::move(fallback);
  auto & c=x.raw.certificate;c.bound=0.;for(int k=0;k<2;++k) {if(q[k]!=0.) {
      c.rows[c.size]=x.physical_rows+2*k+(q[k]<0.);c.weights[c.size++]=std::abs(q[k]);c.bound+=std::abs(q[k]);
  }}x.raw.upper=c.bound;x.raw.fallback.backend_attempted=attempted;
  x.raw.fallback.backend.valid=true;x.raw.fallback.backend.status=0;x.raw.fallback.backend.primal=std::move(native);
  x.raw.fallback.backend.dual.assign(x.physical_rows,0.);x.raw.fallback.backend.certified_bound=c.bound;return x;
}
}
TEST(DemandBackend,CurrentNativeStrictPointIsNotHiddenByFirstFeasibleProposal)
{
  Backend b(box_models(),[](int,const std::vector<double> & q) {return proposals(q,{.1,0.},{-.2,0.},{.9,0.});});
  const auto u=b.upper(0,{1.,0.},deadline());ASSERT_TRUE(u.oracle.admitted);EXPECT_EQ(u.numeric,std::vector<double>({.1,0.}));
  const auto l=b.lower(0,{1.,0.},deadline());ASSERT_TRUE(l.admitted)<<l.reason;EXPECT_FALSE(l.phase_called);
  Backend without_native(box_models(),[](int,const std::vector<double> & q) {return proposals(q,{.1,0.},{-.2,0.},{.9,0.},false);});
  ASSERT_TRUE(without_native.upper(0,{1.,0.},deadline()).oracle.admitted);const auto weaker=without_native.lower(0,{1.,0.},deadline());ASSERT_TRUE(weaker.admitted);
  EXPECT_EQ(l.witness.kind,"POINT");EXPECT_GT(l.witness.value.lo,weaker.witness.value.hi);EXPECT_GE(l.witness.value.lo,.9-1e-14);
}
TEST(DemandBackend,CertifiedMixWinsOverNominallyLargerButWorseMix)
{
  int calls=0;Backend b(box_models(true),[&](int,const std::vector<double> & q) {
    if(++calls==1) {return proposals(q,{-1e-12,0.},{},{},false,true);}
    return proposals(q,{9e-10,1.},{1e-12,1.-1e-10},{},false,true);
  });
  ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);ASSERT_TRUE(b.lower(0,{1.,0.},deadline()).admitted);
  ASSERT_TRUE(b.upper(0,{0.,1.},deadline()).oracle.admitted);const auto l=b.lower(0,{0.,1.},deadline());ASSERT_TRUE(l.admitted)<<l.reason;
  EXPECT_TRUE(l.phase_called);EXPECT_EQ(l.bound_raw,std::vector<double>({1e-12,1.-1e-10}));EXPECT_EQ(l.witness.kind,"MIX");EXPECT_GT(l.witness.value.lo,.99);
}
TEST(DemandBackend,UnexecutedNativePrimalCannotEnterWitnessPool)
{
  std::vector<std::vector<double>> accepted;
  for(double ignored:{.9,-.9,std::numeric_limits<double>::infinity()}) {int calls=0;Backend b(box_models(),[&](int,const std::vector<double> & q) {++calls;return proposals(q,{.1,0.},{},{ignored,0.},false);});
    const auto u=b.upper(0,{1.,0.},deadline());ASSERT_TRUE(u.oracle.admitted);EXPECT_EQ(u.numeric,std::vector<double>({.1,0.}));
    const auto l=b.lower(0,{1.,0.},deadline());ASSERT_TRUE(l.admitted);EXPECT_FALSE(l.phase_called);EXPECT_EQ(calls,1);accepted.push_back(l.witness.point);}
  ASSERT_EQ(accepted.size(),3U);EXPECT_EQ(accepted[0],accepted[1]);EXPECT_EQ(accepted[0],accepted[2]);
}
TEST(DemandBackend,ExtraInvalidPointsCannotBypassOriginalNumericGate)
{
  std::vector<std::vector<double>> accepted;
  for(bool extra:{false,true}) {int calls=0;Backend b(box_models(),[&](int,const std::vector<double> & q) {++calls;
      return extra?proposals(q,{.1,0.},{INFINITY,0.},{1.1,0.}):proposals(q,{.1,0.},{},{},false);});
    ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);const auto l=b.lower(0,{1.,0.},deadline());ASSERT_TRUE(l.admitted);
    EXPECT_FALSE(l.phase_called);EXPECT_EQ(calls,1);EXPECT_TRUE(aruco_precision_landing_cpp::square_root_joint_support_offline::strict_point(box_models()[0].problem,l.witness.point,deadline()));
    accepted.push_back(l.witness.point);}
  ASSERT_EQ(accepted.size(),2U);EXPECT_EQ(accepted[0],accepted[1]);
}
TEST(DemandBackend,AtMostOnePointPerLowerKeepsOriginalCapacity)
{
  int calls=0;Backend b(box_models(),[&](int,const std::vector<double> & q) {const double x=-.9+.01*++calls;return proposals(q,{x,0.},{x-.002,0.},{x+.002,0.});});
  for(int k=0;k<21;++k) {ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);const auto l=b.lower(0,{1.,0.},deadline());ASSERT_TRUE(l.admitted)<<l.reason;EXPECT_FALSE(l.phase_called);}
  ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);const auto l=b.lower(0,{1.,0.},deadline());EXPECT_FALSE(l.admitted);EXPECT_EQ(l.reason,"WITNESS_CAPACITY");
}
TEST(DemandBackend,DuplicateAndEqualScoresKeepOriginalOrder)
{
  Backend b(box_models(),[](int,const std::vector<double> & q) {return proposals(q,{.1,0.},{.1,0.},{.9,0.});});
  for(int k=0;k<24;++k) {ASSERT_TRUE(b.upper(0,{0.,0.},deadline()).oracle.admitted);const auto l=b.lower(0,{0.,0.},deadline());ASSERT_TRUE(l.admitted);EXPECT_EQ(l.bound_raw,std::vector<double>({.1,0.}));EXPECT_FALSE(l.phase_called);}
}
TEST(DemandBackend,ExpiredLowerLatchesBeforeAnyCandidateIsConsumed)
{
  int calls=0;Backend b(box_models(),[&](int,const std::vector<double> & q) {++calls;return proposals(q,{.1,0.},{},{.9,0.});});
  ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);const auto l=b.lower(0,{1.,0.},Clock::now());EXPECT_FALSE(l.admitted);EXPECT_FALSE(l.phase_called);
  EXPECT_FALSE(b.upper(0,{1.,0.},deadline()).oracle.admitted);EXPECT_EQ(calls,1);
}
TEST(DemandBackend,InfeasiblePhaseRemainsFailureAndCannotRetryWithOldCandidates)
{
  Problem p{2,{1.,0.,-1.,0.,1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,-.1,1.,1.,1.,1.}};int calls=0;
  Backend b({{0,0,0,p}},[&](int,const std::vector<double> & q) {++calls;auto x=proposals(q,{},{},{},false);x.initial_rows=x.physical_rows=2;x.raw.certificate.rows[0]=2;return x;});
  ASSERT_TRUE(b.upper(0,{1.,0.},deadline()).oracle.admitted);const auto l=b.lower(0,{1.,0.},deadline());EXPECT_FALSE(l.admitted);EXPECT_TRUE(l.phase_called);EXPECT_FALSE(l.reason.empty());
  EXPECT_FALSE(b.upper(0,{1.,0.},deadline()).oracle.admitted);const auto again=b.lower(0,{1.,0.},deadline());EXPECT_FALSE(again.admitted);EXPECT_FALSE(again.phase_called);EXPECT_EQ(calls,1);
}
