// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include <gtest/gtest.h>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace
{
std::vector<r::Model> models(int count=50)
{
  std::vector<r::Model> out;for(int id=0;id<count;++id) {out.push_back({id,2,0,{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{.6+id*1e-11,1.,1.,1.}}});}return out;
}
std::vector<r::Query> queries(int count=50)
{std::vector<r::Query> out;for(int id=0;id<count;++id) {out.push_back({id,0,{1.,0.},r::Interval()});}return out;}
r::Oracle upper(int) {return {true,{1.,0.,0.,0.,0.,0.,0.,0.},{}};}
std::vector<r::Interval> lower(int leaf) {return {r::Interval(.6+leaf*1e-11),r::Interval()};}
r::Clock::time_point deadline() {return r::Clock::now()+std::chrono::seconds(1);}
r::Result compare(bool initial,std::vector<std::pair<char,int>> & events)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models());return frame.solve(0,queries(),[&](int leaf) {events.push_back({'U',leaf});return upper(leaf);},10.,deadline(),[&](int leaf) {events.push_back({'L',leaf});return lower(leaf);},true,initial);
}
}
TEST(InitialStrictLower,EarlierCertifiedLReducesPaidDiscoveriesWithAllProofs)
{
  std::vector<std::pair<char,int>> old_events,new_events;const auto old=compare(false,old_events),now=compare(true,new_events);ASSERT_TRUE(old.tight);ASSERT_TRUE(now.tight);EXPECT_LT(now.visits.size(),old.visits.size());ASSERT_EQ(new_events.size(),2);EXPECT_EQ(new_events[0],std::make_pair('U',0));EXPECT_EQ(new_events[1],std::make_pair('L',0));EXPECT_EQ(now.lower_requests.size(),1);EXPECT_EQ(now.proofs.size(),50);EXPECT_LE(now.upper-now.lower,1e-9);
  for(const auto & p:now.proofs) {EXPECT_GE(p.upper,.6+p.leaf*1e-11);EXPECT_LE(p.upper,now.upper);}
}
TEST(InitialStrictLower,NoCallbackCannotPretendToCertify)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models(1));int calls=0;
  EXPECT_THROW(frame.solve(0,queries(1),[&](int leaf) {++calls;return upper(leaf);},10.,deadline(),{},true,true),std::runtime_error);EXPECT_EQ(calls,0);EXPECT_FALSE(frame.valid());
}
TEST(InitialStrictLower,StrictFailureRejectsWithoutFallbackDiscovery)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models());int upper_calls=0,lower_calls=0;
  EXPECT_THROW(frame.solve(0,queries(),[&](int leaf) {++upper_calls;return upper(leaf);},10.,deadline(),[&](int)->std::vector<r::Interval> {++lower_calls;throw std::runtime_error("strict failure");},true,true),std::runtime_error);EXPECT_EQ(upper_calls,1);EXPECT_EQ(lower_calls,1);EXPECT_FALSE(frame.valid());
}
TEST(InitialStrictLower,BadStrictDimensionAndNegativeOracleAreRejected)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models(1));
  EXPECT_THROW(frame.solve(0,queries(1),upper,10.,deadline(),[](int) {return std::vector<r::Interval>{};},true,true),std::runtime_error);
  frame.synchronize(2,10.01,10.01,10.06,models(1));int calls=0;
  EXPECT_THROW(frame.solve(0,queries(1),[](int leaf) {auto u=upper(leaf);u.weights[0]=-1e-30;return u;},10.01,deadline(),[&](int leaf) {++calls;return lower(leaf);},true,true),std::runtime_error);EXPECT_EQ(calls,0);
}
TEST(InitialStrictLower,ExpiredClockAndWrongVersionDoNotCallLower)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models(1));int calls=0;const auto strict=[&](int leaf) {++calls;return lower(leaf);};
  EXPECT_THROW(frame.solve(0,queries(1),upper,10.,r::Clock::now(),strict,true,true),std::runtime_error);
  frame.synchronize(2,10.01,10.01,10.06,models(1));auto q=queries(1);q[0].revision=1;
  EXPECT_THROW(frame.solve(0,q,upper,10.01,deadline(),strict,true,true),std::runtime_error);EXPECT_EQ(calls,0);
}
TEST(InitialStrictLower,SamePNextGroupReusesPaidPointButNewGenerationPaysAgain)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models(1));int calls=0;const auto strict=[&](int leaf) {++calls;return lower(leaf);};ASSERT_TRUE(frame.solve(0,queries(1),upper,10.,deadline(),strict,true,true).tight);ASSERT_TRUE(frame.solve(1,queries(1),upper,10.,deadline(),strict,true,true).tight);EXPECT_EQ(calls,1);
  frame.synchronize(2,10.01,10.01,10.06,models(1));ASSERT_TRUE(frame.solve(0,queries(1),upper,10.01,deadline(),strict,true,true).tight);EXPECT_EQ(calls,2);
}
TEST(InitialStrictLower,StaleAndOutOfOrderCannotDiscover)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models(1));int calls=0;const auto strict=[&](int leaf) {++calls;return lower(leaf);};
  EXPECT_THROW(frame.solve(1,queries(1),upper,10.,deadline(),strict,true,true),std::runtime_error);
  frame.synchronize(2,10.01,10.01,10.06,models(1));
  EXPECT_THROW(frame.solve(0,queries(1),upper,10.07,deadline(),strict,true,true),std::runtime_error);EXPECT_EQ(calls,0);
}
TEST(InitialStrictLower,UpperFinishingAfterDeadlineCannotInvokeStrictCallback)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models(1));const auto end=r::Clock::now()+std::chrono::milliseconds(250);int upper_calls=0,lower_calls=0;
  EXPECT_THROW(frame.solve(0,queries(1),[&](int leaf) {++upper_calls;while(r::Clock::now()<end) {}return upper(leaf);},10.,end,[&](int leaf) {++lower_calls;return lower(leaf);},true,true),std::runtime_error);EXPECT_EQ(upper_calls,1);EXPECT_EQ(lower_calls,0);EXPECT_FALSE(frame.valid());
}
