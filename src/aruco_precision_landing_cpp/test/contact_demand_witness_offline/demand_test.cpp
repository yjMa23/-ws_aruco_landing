// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include <gtest/gtest.h>
#include <stdexcept>
using namespace aruco_precision_landing_cpp::row_cone_offline;
namespace
{
Model model(int id,double upper) {return {id,0,0,{2,{1.,0.,-1.,0.},{upper,1.}}};}
Query query(int id,double sign=1.) {return {id,0,{sign,0.},Interval(0.)};}
Oracle upper(int) {Oracle o;o.admitted=true;o.weights.assign(6,0.);o.weights[0]=1.;return o;}
std::vector<Interval> point(int id) {return {Interval(id==0?.25:.5),Interval(0.)};}
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(2);}
}
TEST(DemandWitness,OnlyTheGlobalTopNeedsAStrictPoint)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25),model(1,.5)});int u=0,l=0;
  const auto r=f.solve(0,{query(0),query(1)},[&](int id){++u;return upper(id);},1.,deadline(),[&](int id){++l;return point(id);});
  EXPECT_TRUE(r.tight);EXPECT_EQ(u,1);EXPECT_EQ(l,1);EXPECT_EQ(r.lower_leaf,1);EXPECT_EQ(r.lower_requests.size(),1U);
  ASSERT_EQ(r.visits.size(),1U);EXPECT_TRUE(r.visits[0].point.empty());EXPECT_NEAR(r.upper,.5,1e-12);
}
TEST(DemandWitness,MissingLowerNeverBecomesTight)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});
  EXPECT_THROW(f.solve(0,{query(0)},upper,1.,deadline(),[](int){return std::vector<Interval>{};}),std::runtime_error);EXPECT_FALSE(f.valid());
}
TEST(DemandWitness,LoosePointStopsWithoutRepeatedOracleSearch)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});int calls=0;
  const auto r=f.solve(0,{query(0)},upper,1.,deadline(),[&](int){++calls;return std::vector<Interval>{Interval(0.),Interval(0.)};});
  EXPECT_FALSE(r.tight);EXPECT_FALSE(f.valid());EXPECT_EQ(calls,1);
}
TEST(DemandWitness,SameImmutablePReusesOnlyItsCertifiedPoint)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});f.solve(0,{query(0)},upper,1.,deadline(),point);
  auto q=query(0);q.q[0]=2.;const auto r=f.solve(1,{q},[](int)->Oracle{throw std::runtime_error("unexpected upper");},1.,deadline(),[](int)->std::vector<Interval>{throw std::runtime_error("unexpected lower");});
  EXPECT_TRUE(r.tight);EXPECT_TRUE(r.lower_requests.empty());EXPECT_TRUE(r.visits.empty());EXPECT_EQ(r.lower_group,0);
}
TEST(DemandWitness,NewGenerationClearsStrictPointQualification)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});f.solve(0,{query(0)},upper,1.,deadline(),point);
  f.synchronize(2,2.,2.,2.05,{model(0,.125)});int calls=0;
  const auto r=f.solve(0,{query(0)},upper,2.,deadline(),[&](int){++calls;return std::vector<Interval>{Interval(.125),Interval(0.)};});
  EXPECT_TRUE(r.tight);EXPECT_EQ(calls,1);
}
TEST(DemandWitness,NegativeUpperRemainsRejectedBeforeLower)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});int calls=0;
  EXPECT_THROW(f.solve(0,{query(0)},[](int id){auto o=upper(id);o.weights[1]=-1e-15;return o;},1.,deadline(),[&](int id){++calls;return point(id);}),std::runtime_error);
  EXPECT_EQ(calls,0);EXPECT_FALSE(f.valid());
}
TEST(DemandWitness,ZeroDirectionStillNeedsNonemptyEvidence)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});int calls=0;
  const auto r=f.solve(0,{query(0,0.)},[](int){Oracle o;o.admitted=true;o.weights.assign(6,0.);return o;},1.,deadline(),[&](int id){++calls;return point(id);});
  EXPECT_TRUE(r.tight);EXPECT_EQ(calls,1);
}
TEST(DemandWitness,LowerFailureInvalidatesAndNextGenerationCanRecover)
{
  Frame f;f.synchronize(1,1.,1.,1.05,{model(0,.25)});
  EXPECT_THROW(f.solve(0,{query(0)},upper,1.,deadline(),[](int)->std::vector<Interval>{throw std::runtime_error("phase failure");}),std::runtime_error);
  EXPECT_FALSE(f.valid());f.synchronize(2,2.,2.,2.05,{model(0,.25)});EXPECT_TRUE(f.solve(0,{query(0)},upper,2.,deadline(),point).tight);
}
