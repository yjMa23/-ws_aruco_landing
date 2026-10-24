// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include "../contact_row_cone_offline/completion.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <xmmintrin.h>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace
{
r::Clock::time_point end() {return r::Clock::now()+std::chrono::seconds(1);}
r::Problem quartet(double bound=0.)
{
  return {7,{-1.,-1.,-1.,0.,0.,0.,0., -1.,1.,1.,0.,0.,0.,0., 1.,-1.,1.,0.,0.,0.,0., 1.,1.,-1.,0.,0.,0.,0., 0.,0.,0.,0.,0.,0.,1., 0.,0.,0.,0.,0.,0.,-1.},{bound,bound,bound,bound,1.,1.}};
}
std::pair<int,r::Result> transaction(bool completed,bool four)
{
  const r::Problem p=four?quartet():r::Problem{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,0.,1.,1.}};r::Frame f;f.synchronize(1,1.,1.,1.05,{{42,2,0,p}});int calls=0;r::Result result;
  for(int g=0;g<2;++g) {std::vector<double> q(p.columns,0.);for(int k=0;k<(four?3:1);++k) {q[k]=(four?-1.:1.)*(g?-1.:1.);}
    result=f.solve(g,{{0,0,q,r::Interval(0.)}},[&](int) {++calls;r::Oracle o;o.admitted=true;o.weights.assign(p.b.size()+2*p.columns,0.);if(g==0) {o.weights[0]=1.;}else if(four) {o.weights[1]=o.weights[2]=o.weights[3]=1.;}else {o.weights[1]=1.;}o.point.assign(p.columns,r::Interval(0.));return o;},1.,end(),{},true,false,completed);EXPECT_TRUE(result.tight);
  }return {calls,result};
}
}
TEST(CompletedFamily,ExactOppositeAndUnitBoxIndices)
{
  const r::Problem p{2,{1.,0.,-1.,0.},{.2,.3}};EXPECT_EQ(r::opposite_rows(p,0),std::vector<int>({1}));EXPECT_EQ(r::opposite_rows(p,2),std::vector<int>({1}));EXPECT_EQ(r::opposite_rows(p,4),std::vector<int>({5}));
}
TEST(CompletedFamily,FourOriginalRowsGiveExactNegativeWithoutClipping)
{
  const auto p=quartet(.5);EXPECT_EQ(r::opposite_rows(p,0),std::vector<int>({1,2,3}));const auto e=r::expand_rows({0},{-2.},{{1,2,3}});ASSERT_TRUE(e.valid);EXPECT_EQ(e.rows,std::vector<int>({1,2,3}));EXPECT_EQ(e.weights,std::vector<double>({2.,2.,2.}));double rhs=0.;for(std::size_t i=0;i<e.rows.size();++i) {rhs+=e.weights[i]*p.b[e.rows[i]];}EXPECT_EQ(rhs,3.);
}
TEST(CompletedFamily,FloatingPointSumZeroIsNotAnExactFourRowIdentity)
{
  const r::Problem p{2,{1.,0.,1e-20,0.,-1.,0.,0.,0.},{1.,1.,1.,1.}};EXPECT_EQ((1.+1e-20)-1.,0.);EXPECT_TRUE(r::opposite_rows(p,1).empty());
}
TEST(CompletedFamily,UnpairedRowsRemainUnsupportedAndUnchanged)
{
  const r::Problem p{2,{1.,1.},{.2}};const auto a=p.a,b=p.b;EXPECT_TRUE(r::opposite_rows(p,0).empty());EXPECT_FALSE(r::expand_rows({0},{-1.},{{}}).valid);EXPECT_EQ(p.a,a);EXPECT_EQ(p.b,b);
}
TEST(CompletedFamily,RepeatedTargetRowsAccumulateAllPositiveContributions)
{
  const auto e=r::expand_rows({0,1},{-2.,3.},{{1},{0}});ASSERT_TRUE(e.valid);EXPECT_EQ(e.rows,std::vector<int>({1}));EXPECT_EQ(e.weights,std::vector<double>({5.}));
}
TEST(CompletedFamily,PositiveAndZeroTermsDoNotNeedCompletion)
{
  const auto e=r::expand_rows({0,1},{2.,0.},{{},{}});ASSERT_TRUE(e.valid);EXPECT_EQ(e.rows,std::vector<int>({0}));EXPECT_EQ(e.weights,std::vector<double>({2.}));
}
TEST(CompletedFamily,OverflowAndNonfiniteAreRejected)
{
  EXPECT_FALSE(r::expand_rows({0,1},{-1e308,1e308},{{1},{}}).valid);
  EXPECT_THROW(r::expand_rows({0},{NAN},{{1}}),std::invalid_argument);
}
TEST(CompletedFamily,InvalidShapeDuplicateAndIndicesReject)
{
  EXPECT_THROW(r::expand_rows({0,0},{1.,2.},{{},{}}),std::invalid_argument);
  EXPECT_THROW(r::expand_rows({0},{-1.},{{-1}}),std::invalid_argument);
  const r::Problem p{2,{1.},{1.}};EXPECT_THROW(r::opposite_rows(p,0),std::invalid_argument);
}
TEST(CompletedFamily,CurrentSignedFamilyAvoidsSecondDiscoveryWithOriginalStrictPoint)
{
  const auto old=transaction(false,false),now=transaction(true,false);EXPECT_EQ(old.first,2);EXPECT_EQ(now.first,1);ASSERT_EQ(now.second.proofs.size(),1U);EXPECT_EQ(now.second.proofs[0].rows,std::vector<int>({1}));EXPECT_EQ(now.second.proofs[0].signed_weights,std::vector<double>({-1.}));EXPECT_GT(now.second.completed_trials,0);
}
TEST(CompletedFamily,FourRowCompletionAvoidsSecondDiscoveryInSevenDimensions)
{
  const auto old=transaction(false,true),now=transaction(true,true);EXPECT_EQ(old.first,2);EXPECT_EQ(now.first,1);EXPECT_EQ(now.second.proofs[0].rows,std::vector<int>({1,2,3}));ASSERT_EQ(now.second.proofs[0].weights.size(),3U);for(double w:now.second.proofs[0].weights) {EXPECT_NEAR(w,1.,1e-12);}EXPECT_LE(now.second.upper-now.second.lower,1e-9);
}
TEST(CompletedFamily,WrongVersionTimeoutAndFtzStillFailClosed)
{
  const r::Problem p{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,0.,1.,1.}};r::Frame f;f.synchronize(1,1.,1.,1.05,{{42,2,0,p}});const auto oracle=[](int) {return r::Oracle{};};
  EXPECT_THROW(f.solve(0,{{0,1,{1.,0.},r::Interval(0.)}},oracle,1.,end(),{},true,false,true),std::runtime_error);EXPECT_FALSE(f.valid());f.synchronize(2,1.01,1.01,1.06,{{42,2,0,p}});
  EXPECT_THROW(f.solve(0,{{0,0,{1.,0.},r::Interval(0.)}},oracle,1.01,r::Clock::now(),{},true,false,true),std::runtime_error);EXPECT_FALSE(f.valid());
  const auto csr=_mm_getcsr();_mm_setcsr(csr|0x8040);
  EXPECT_THROW(f.synchronize(3,1.02,1.02,1.07,{{42,2,0,p}}),std::runtime_error);_mm_setcsr(csr);
}
TEST(CompletedFamily,NewGenerationRevalidatesChangedOriginalRows)
{
  r::Frame f;
  for(int generation=1;generation<=2;++generation) {r::Problem p{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,0.,1.,1.}};if(generation==2) {p.a[3]=1.;}const double now=1.+(generation-1)*.01;const std::uint64_t revision=generation-1;f.synchronize(generation,now,now,now+.05,{{42,2,revision,p}});int calls=0;r::Result out;
    for(int group=0;group<2;++group) {out=f.solve(group,{{0,revision,{group?-1.:1.,0.},r::Interval(0.)}},[&](int) {++calls;r::Oracle o;o.admitted=true;o.weights.assign(8,0.);o.point.assign(2,r::Interval(0.));if(group==0) {o.weights[0]=1.;}else if(generation==1) {o.weights[1]=1.;}else {o.weights[5]=1.;o.point.assign(2,r::Interval(-1.));}return o;},now,end(),{},true,false,true);ASSERT_TRUE(out.tight);}
    EXPECT_EQ(calls,generation==1?1:2);if(generation==2) {EXPECT_GT(out.completion_rejections,0);}
  }
}
TEST(CompletedFamily,OutOfOrderStaleAndFailedOracleStillInvalidate)
{
  const r::Problem p{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,0.,1.,1.}};r::Frame f;const auto failed=[](int) {return r::Oracle{};};f.synchronize(1,1.,1.,1.05,{{42,2,0,p}});
  EXPECT_THROW(f.solve(1,{{0,0,{1.,0.},r::Interval(0.)}},failed,1.,end(),{},true,false,true),std::runtime_error);EXPECT_FALSE(f.valid());f.synchronize(2,1.01,1.01,1.06,{{42,2,0,p}});
  EXPECT_THROW(f.solve(0,{{0,0,{1.,0.},r::Interval(0.)}},failed,1.1,end(),{},true,false,true),std::runtime_error);EXPECT_FALSE(f.valid());f.synchronize(3,1.02,1.02,1.07,{{42,2,0,p}});
  EXPECT_THROW(f.solve(0,{{0,0,{1.,0.},r::Interval(0.)}},failed,1.02,end(),{},true,false,true),std::runtime_error);EXPECT_FALSE(f.valid());
}
