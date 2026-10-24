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
