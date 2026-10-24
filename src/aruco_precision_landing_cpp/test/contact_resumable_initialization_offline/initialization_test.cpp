// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include <gtest/gtest.h>
#include <set>
#include <stdexcept>
#include <type_traits>
namespace n=aruco_precision_landing_cpp::native_forest_offline;
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace
{
n::History history(bool harmonic=false)
{n::History h;for(int i=0;i<10;++i) {const double t=.1*i;h.push_back({t,harmonic?.1*std::sin(.7*t):.3+.1*t,.02});}return h;}
void strip(n::Json & x)
{
  static const std::set<std::string> clocks{"whole_s","build_s","refined_build_s","prepare_s","solve_s","certify_s","total_s","cache_s","basis_s","scan_s","pivot_s","backend_whole_s"};
  if(x.is_object()) {for(auto it=x.begin();it!=x.end();) {if(clocks.count(it.key())) {it=x.erase(it);}else {strip(it.value());++it;}}}
  else if(x.is_array()) {for(auto & value:x) {strip(value);}}
}
}
TEST(ResumableForest,OneStepRunsAtMostOneOriginalNode)
{
  int calls=0;n::Builder b(0,history(),.9,[&](const n::Json &){++calls;});EXPECT_FALSE(b.done());
  EXPECT_THROW(b.result(),std::logic_error);
  EXPECT_TRUE(b.step());EXPECT_EQ(calls,1);EXPECT_FALSE(b.done());EXPECT_TRUE(b.step());EXPECT_TRUE(b.done());EXPECT_TRUE(b.result()["complete"].get<bool>());
  EXPECT_FALSE(b.step());EXPECT_EQ(calls,1);
}
TEST(ResumableForest,HarmonicNodesAndSummaryMatchOriginalOrderAndValues)
{
  std::vector<n::Json> old,now;auto expected=n::solve_axis(2,history(true),.9,[&](const n::Json & x){old.push_back(x);});
  n::Builder b(2,history(true),.9,[&](const n::Json & x){now.push_back(x);});
  while(!b.done()) {const auto count=now.size();b.step();EXPECT_LE(now.size()-count,1U);}
  auto actual=b.result();for(auto & x:old) {strip(x);}for(auto & x:now) {strip(x);}strip(expected);strip(actual);
  EXPECT_EQ(old,now);EXPECT_EQ(expected,actual);EXPECT_EQ(actual["H_s"],0);
}
TEST(ResumableForest,OwnsTheOriginalCausalSnapshot)
{
  auto h=history();n::Builder b(0,h,.9,[](const n::Json &){});h.back().value=100.;while(!b.done()) {b.step();}
  EXPECT_TRUE(b.result()["complete"].get<bool>());
}
TEST(ResumableForest,CallbackFailureIsLatchedWithoutRetry)
{
  int calls=0;n::Builder b(0,history(),.9,[&](const n::Json &){++calls;throw std::runtime_error("write failure");});
  EXPECT_THROW(b.step(),std::runtime_error);
  EXPECT_THROW(b.step(),std::runtime_error);EXPECT_EQ(calls,1);
  EXPECT_THROW(b.result(),std::logic_error);
}
TEST(ResumableForest,InvalidCausalOrNonfiniteSnapshotRejected)
{
  EXPECT_THROW((n::Builder(0,history(),.8,[](const n::Json &){})),std::invalid_argument);
  auto h=history();h.back().time=h[h.size()-2].time;
  EXPECT_THROW((n::Builder(0,h,.9,[](const n::Json &){})),std::invalid_argument);
  h=history();h.back().value=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((n::Builder(0,h,.9,[](const n::Json &){})),std::invalid_argument);
}
TEST(ResumableAxis,PartialInitializationCannotPredictOrAcceptAppend)
{
  p::Axis a(0,history(),.9,[](p::Json){},true,true,{},true);EXPECT_FALSE(a.initialized());
  const auto r=a.predict(.9,true,true);EXPECT_FALSE(r["complete"].get<bool>());EXPECT_EQ(r["reason"],"NOT_INITIALIZED");EXPECT_EQ(r["H_s"],0);
  EXPECT_THROW(a.append({1.,.4,.02}),std::logic_error);EXPECT_EQ(a.history().size(),10U);
  while(!a.initialized()) {a.initialize_step();}EXPECT_TRUE(a.predict(.9,true,true)["complete"].get<bool>());
}
TEST(ResumableAxis,CompleteInitializationPreservesAllOriginalEvents)
{
  std::vector<p::Json> old,now;p::Axis expected(0,history(),.9,[&](p::Json x){old.push_back(x);},true,true);
  p::Axis actual(0,history(),.9,[&](p::Json x){now.push_back(x);},true,true,{},true);
  while(!actual.initialized()) {actual.initialize_step();}const auto count=now.size();actual.initialize_step();EXPECT_EQ(now.size(),count);
  auto a=expected.predict(.9,true,true),b=actual.predict(.9,true,true);for(auto & x:old) {strip(x);}for(auto & x:now) {strip(x);}strip(a);strip(b);
  // 零方向诊断中的未使用NaN按原发布协议编码为null，比较实际发布值而非NaN自相等。
  EXPECT_EQ(n::Json(old).dump(),n::Json(now).dump());EXPECT_EQ(a.dump(),b.dump());
}
TEST(ResumableAxis,InitializationOutputFailureCannotExposePartialState)
{
  p::Axis a(0,history(),.9,[](p::Json){throw std::runtime_error("output failed");},true,true,{},true);
  EXPECT_THROW(a.initialize_step(),std::runtime_error);
  EXPECT_THROW(a.initialize_step(),std::runtime_error);EXPECT_FALSE(a.initialized());
  EXPECT_FALSE(a.predict(.9,true,true)["complete"].get<bool>());
}
TEST(ResumableAxis,OwnedCallbackRequiresStableObjectAddress)
{
  EXPECT_FALSE(std::is_move_constructible_v<p::Axis>);
  EXPECT_FALSE(std::is_move_assignable_v<p::Axis>);
}
