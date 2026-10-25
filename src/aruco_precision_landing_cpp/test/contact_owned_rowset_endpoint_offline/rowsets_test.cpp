// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "rowsets.hpp"
#include <gtest/gtest.h>
#include <cfenv>
namespace q=aruco_precision_landing_cpp::owned_rowset_endpoint_offline;
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace
{
r::Model box(int n=2) {r::Model m{4,2,7,{n,{},{}}};for(int k=0;k<n;++k) {for(int sign:{1,-1}) {for(int j=0;j<n;++j) {m.problem.a.push_back(j==k?sign:0.);}m.problem.b.push_back(.5);}}return m;}
std::vector<r::Query> queries(int n=2) {std::vector<r::Query> v;for(int k=0;k<4;++k) {std::vector<double> d(n,1.);if(k%2==0) {for(auto & x:d) {x=-x;}}v.push_back({0,7,d,r::Interval(.2)});}return v;}
auto run(const r::Model & m,const std::vector<std::vector<int>> & sets,const std::vector<r::Query> & v) {return q::evaluate(m,sets,v,1,10.,10.,10.05,q::Clock::now()+std::chrono::seconds(1));}
}
TEST(OwnedRows, PositiveNegativeAndDuplicateSetsKeepNonnegativeCompleteProofs)
{auto a=run(box(),{{0,2},{0,2},{},{},{},{}},queries());EXPECT_EQ(a.factorizations,1);EXPECT_EQ(a.trials,4);EXPECT_EQ(a.certifications,8);for(const auto & p:a.proofs) {EXPECT_NEAR(p.upper,1.2,1e-12);for(double w:p.weights) {EXPECT_GE(w,0.);}}}
TEST(OwnedRows, SevenDimensionsUseOriginalRowsAndExactOpposites)
{auto a=run(box(7),{{0,2,4,6,8,10,12},{},{},{}},queries(7));ASSERT_EQ(a.proofs.size(),4u);for(const auto & p:a.proofs) {EXPECT_NEAR(p.upper,3.7,1e-12);}}
TEST(OwnedRows, ThinProjectionPaysUncoveredUnitboxResidual)
{auto a=run(box(),{{0},{},{},{},{},{}},queries());for(const auto & p:a.proofs) {EXPECT_NEAR(p.upper,1.7,1e-12);}}
TEST(OwnedRows, RankFailureAndEmptySetsKeepSafeBox)
{auto m=box();m.problem.a[4]=1.;m.problem.a[5]=0.;auto a=run(m,{{0,2},{},{},{},{},{}},queries());EXPECT_EQ(a.proofs.size(),4u);for(const auto & p:a.proofs) {EXPECT_GE(p.upper,1.2);}}
TEST(OwnedRows, MissingOppositeRetainsFullBox)
{auto m=box();m.problem.a[2]=.2;auto a=run(m,{{0},{},{},{},{},{}},queries());EXPECT_NEAR(a.proofs[0].upper,2.2,1e-12);}
TEST(OwnedRows, BadRowAndDuplicateWithinSetAreRejected)
{EXPECT_THROW(run(box(),{{100},{},{},{},{},{}},queries()),std::runtime_error);
 EXPECT_THROW(run(box(),{{0,0},{},{},{},{},{}},queries()),std::runtime_error);}
TEST(OwnedRows, WrongVersionAndNonfiniteDirectionsAreRejected)
{auto v=queries();v[0].revision=8;EXPECT_THROW(run(box(),{{},{},{},{},{},{}},v),std::runtime_error);
 v=queries();v[0].q[0]=std::numeric_limits<double>::quiet_NaN();EXPECT_THROW(run(box(),{{},{},{},{},{},{}},v),std::runtime_error);}
TEST(OwnedRows, StaleRollbackGenerationAndDeadlineAreRejected)
{auto m=box();auto v=queries();std::vector<std::vector<int>> s(6);
 EXPECT_THROW(q::evaluate(m,s,v,1,10.,10.051,11.,q::Clock::now()+std::chrono::seconds(1)),std::runtime_error);
 EXPECT_THROW(q::evaluate(m,s,v,1,10.,9.,11.,q::Clock::now()+std::chrono::seconds(1)),std::runtime_error);
 EXPECT_THROW(q::evaluate(m,s,v,0,10.,10.,11.,q::Clock::now()+std::chrono::seconds(1)),std::runtime_error);
 EXPECT_THROW(q::evaluate(m,s,v,1,10.,10.,11.,q::Clock::now()),std::runtime_error);}
TEST(OwnedRows, BadShapeMutableConstantAndFloatingEnvironmentAreRejected)
{auto m=box();m.problem.a.pop_back();EXPECT_THROW(run(m,{{},{},{},{},{},{}},queries()),std::runtime_error);
 auto v=queries();v[0].constant.lo=1.;v[0].constant.hi=0.;EXPECT_THROW(run(box(),{{},{},{},{},{},{}},v),std::runtime_error);
 std::fesetround(FE_UPWARD);EXPECT_THROW(run(box(),{{},{},{},{},{},{}},queries()),std::runtime_error);std::fesetround(FE_TONEAREST);}
