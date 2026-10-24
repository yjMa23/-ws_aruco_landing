// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "live_backend.hpp"
#include <gtest/gtest.h>
using namespace aruco_precision_landing_cpp::row_cone_offline;
namespace
{
Model model() {return {0,0,0,{2,{2.,0.,-1.,0.,0.,4.,0.,-2.},{1.,.75,3.,1.}}};}
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(2);}
}
TEST(RowConeLive, RealDiscoveryHasOwnedRawAndNoPrepaidOracle) {
  LiveBackend b({model()});const auto a=b.discover(0,{1.,0.},deadline());ASSERT_TRUE(a.oracle.admitted)<<a.reason;
  EXPECT_TRUE(a.support.native_called);EXPECT_EQ(a.support.status,0);EXPECT_EQ(a.oracle.weights,a.support.weights);
  EXPECT_EQ(a.oracle.point.size(),2U);EXPECT_TRUE(a.lower.numeric_gate);EXPECT_TRUE(a.lower.valid);
  const auto c=b.discover(0,{-1.,0.},deadline());ASSERT_TRUE(c.oracle.admitted)<<c.reason;
  EXPECT_EQ(c.support.status,0);EXPECT_NE(c.support.primal,a.support.primal);EXPECT_NEAR(a.support.primal[0],.5,1e-12);
}
TEST(RowConeLive, ZeroNeedsActualStrictPhase) {
  LiveBackend b({model()});const auto a=b.discover(0,{0.,0.},deadline());ASSERT_TRUE(a.oracle.admitted)<<a.reason;
  EXPECT_FALSE(a.support.native_called);EXPECT_TRUE(a.phase_called);EXPECT_TRUE(a.phase.native_called);
  EXPECT_EQ(a.phase.certificate.state,1);EXPECT_TRUE(a.lower.numeric_gate);
}
TEST(RowConeLive, RealFrameUsesLiveCallbacks) {
  const std::vector<Model> models{model()};LiveBackend b(models);Frame f;f.synchronize(1,1.,1.,1.05,models);
  const auto a=f.solve(0,{{0,0,{1.,0.},Interval(0.)}},[&](int leaf){return b.discover(leaf,{1.,0.},deadline()).oracle;},1.,deadline());
  EXPECT_TRUE(a.tight);EXPECT_EQ(a.visits.size(),1U);EXPECT_NEAR(a.upper,.5,1e-12);
}
TEST(RowConeLive, DeadlinePoisonsBackendAndNewFrameCanRecover) {
  LiveBackend b({model()});const auto a=b.discover(0,{1.,0.},Clock::now());EXPECT_FALSE(a.oracle.admitted);EXPECT_FALSE(b.valid());
  EXPECT_EQ(b.discover(0,{1.,0.},deadline()).reason,"BACKEND_INVALID");LiveBackend fresh({model()});EXPECT_TRUE(fresh.discover(0,{1.,0.},deadline()).oracle.admitted);
}
TEST(RowConeLive, NonfiniteInputCannotSupplyStrictPoint) {
  LiveBackend b({model()});const auto a=b.discover(0,{std::numeric_limits<double>::infinity(),0.},deadline());
  EXPECT_FALSE(a.oracle.admitted);EXPECT_FALSE(b.valid());EXPECT_FALSE(a.phase_called);
}
TEST(RowConeLive, MissingLeafInvalidatesBackend) {
  LiveBackend b({model()});EXPECT_FALSE(b.discover(1,{1.,0.},deadline()).oracle.admitted);EXPECT_FALSE(b.valid());
}
TEST(RowConeLive, ExactMixRetainsRawNumericPoint) {
  using namespace aruco_precision_landing_cpp::square_root_joint_support_offline;
  auto p=model().problem;WitnessBank bank(p);ASSERT_TRUE(bank.offer({0.,0.},deadline()));
  const std::vector<double> raw{.5000000001,0.};const auto a=bank.bound({1.,0.},raw,deadline());
  ASSERT_TRUE(a.valid);EXPECT_TRUE(a.numeric_gate);EXPECT_EQ(a.kind,"MIX");EXPECT_EQ(a.point,raw);EXPECT_GT(a.tau,0.);EXPECT_LT(a.tau,1.);
}
