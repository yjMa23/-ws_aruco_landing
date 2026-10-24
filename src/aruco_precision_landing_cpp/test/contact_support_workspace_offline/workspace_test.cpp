// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include "../contact_row_cone_offline/completion.hpp"
#include <gtest/gtest.h>
#include <cstring>
#include <random>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace
{
std::uint64_t bits(double x) {std::uint64_t b;std::memcpy(&b,&x,sizeof(b));return b;}
void empty(const r::Expansion & e) {EXPECT_FALSE(e.valid);EXPECT_TRUE(e.rows.empty());EXPECT_TRUE(e.weights.empty());}
void seed(r::Expansion & e) {e={true,{42},{3.}};}
r::Clock::time_point end() {return r::Clock::now()+std::chrono::seconds(1);}
}
TEST(SupportWorkspace,ReuseAndReturningInterfaceMatchIndependentOrderedMapBitsInTwoAndSevenDimensions)
{
  std::mt19937_64 random(193);r::Expansion reused;reused.rows.reserve(21);reused.weights.reserve(21);
  for(int n:{2,7}) {for(int trial=0;trial<2500;++trial) {std::vector<int> ids;std::vector<double> values;std::vector<std::vector<int>> opposite;std::map<int,double> expected;
    for(int k=0;k<n;++k) {ids.push_back(k);const double v=std::ldexp(static_cast<double>(random()%1024),static_cast<int>(random()%40)-20)*(random()%2?-1.:1.);values.push_back(v);const int row=random()%12;opposite.push_back(random()%2?std::vector<int>{row}:std::vector<int>{row,(row+1)%12,(row+2)%12});
      if(v>0.) {expected[k]+=v;}else if(v<0.) {for(int id:opposite.back()) {expected[id]+=-v;}}}
    const auto fresh=r::expand_rows(ids,values,opposite);r::expand_rows(ids,values,opposite,reused);ASSERT_TRUE(fresh.valid);ASSERT_TRUE(reused.valid);ASSERT_EQ(fresh.rows,reused.rows);ASSERT_EQ(reused.rows.size(),expected.size());std::size_t k=0;
    for(const auto & pair:expected) {EXPECT_EQ(reused.rows[k],pair.first);EXPECT_EQ(bits(reused.weights[k]),bits(pair.second));EXPECT_EQ(bits(fresh.weights[k]),bits(pair.second));++k;}
  }}
}
TEST(SupportWorkspace,All21SlotsKeepStorageAcrossSuccessfulAndFailedReuse)
{
  r::Expansion e;e.rows.reserve(21);e.weights.reserve(21);const auto * rows=e.rows.data();const auto * weights=e.weights.data();std::vector<int> ids;std::vector<double> values;std::vector<std::vector<int>> opposite;
  for(int k=0;k<7;++k) {ids.push_back(k);values.push_back(-1.);opposite.push_back({20+3*k,21+3*k,22+3*k});}
  for(int trial=0;trial<20;++trial) {r::expand_rows(ids,values,opposite,e);ASSERT_TRUE(e.valid);ASSERT_EQ(e.rows.size(),21U);for(int k=0;k<21;++k) {EXPECT_EQ(e.rows[k],20+k);EXPECT_EQ(e.weights[k],1.);}
    EXPECT_EQ(e.rows.data(),rows);EXPECT_EQ(e.weights.data(),weights);r::expand_rows({0},{-1.},{{}},e);empty(e);EXPECT_EQ(e.rows.data(),rows);EXPECT_EQ(e.weights.data(),weights);}
}
TEST(SupportWorkspace,UnsupportedAndOverflowErasePriorValidOutputThenRecover)
{
  r::Expansion e;seed(e);r::expand_rows({0},{-1.},{{}},e);empty(e);r::expand_rows({0,1},{-1e308,1e308},{{1},{}},e);empty(e);
  r::expand_rows({0,1},{-2.,3.},{{1},{}},e);ASSERT_TRUE(e.valid);EXPECT_EQ(e.rows,std::vector<int>({1}));EXPECT_EQ(e.weights,std::vector<double>({5.}));
}
TEST(SupportWorkspace,BadShapeDuplicateAndNegativeIndicesInvalidateAndEmpty)
{
  r::Expansion e;seed(e);
  EXPECT_THROW(r::expand_rows({0},{},{{}},e),std::invalid_argument);empty(e);seed(e);
  EXPECT_THROW(r::expand_rows({0,0},{1.,2.},{{},{}},e),std::invalid_argument);empty(e);seed(e);
  EXPECT_THROW(r::expand_rows({-1},{1.},{{}},e),std::invalid_argument);empty(e);seed(e);
  EXPECT_THROW(r::expand_rows({0},{-1.},{{-1}},e),std::invalid_argument);empty(e);seed(e);
  EXPECT_THROW(r::expand_rows({0},{-1.},{{1,1,2}},e),std::invalid_argument);empty(e);
}
TEST(SupportWorkspace,NonfiniteAndBadOppositeShapeInvalidateAndEmpty)
{
  r::Expansion e;
  for(double v:{NAN,INFINITY,-INFINITY}) {seed(e);EXPECT_THROW(r::expand_rows({0},{v},{{1}},e),std::invalid_argument);empty(e);}
  seed(e);EXPECT_THROW(r::expand_rows({0},{-1.},{{1,2}},e),std::invalid_argument);empty(e);
}
TEST(SupportWorkspace,AliasedInputsThrowWithoutErasingThemButRevokeOldValid)
{
  r::Expansion e;seed(e);const auto rows=e.rows;const auto weights=e.weights;
  EXPECT_THROW(r::expand_rows(e.rows,{1.},{{}},e),std::invalid_argument);EXPECT_FALSE(e.valid);EXPECT_EQ(e.rows,rows);EXPECT_EQ(e.weights,weights);seed(e);
  EXPECT_THROW(r::expand_rows({0},e.weights,{{}},e),std::invalid_argument);EXPECT_FALSE(e.valid);EXPECT_EQ(e.rows,rows);EXPECT_EQ(e.weights,weights);
  r::expand_rows({0},{2.},{{}},e);EXPECT_TRUE(e.valid);EXPECT_EQ(e.weights,std::vector<double>({2.}));
}
TEST(SupportWorkspace,SignedZeroDoesNotCreateAnExtraRowOrRetainOldOutput)
{
  r::Expansion e;seed(e);r::expand_rows({0,1},{-0.,0.},{{},{}},e);EXPECT_TRUE(e.valid);EXPECT_TRUE(e.rows.empty());EXPECT_TRUE(e.weights.empty());
}
TEST(SupportWorkspace,CachedWinnersOwnTheirStorageAcrossLeavesSignsGroupsAndNewGeneration)
{
  for(int n:{2,7}) {r::Frame frame;r::Result saved;
    for(int generation=1;generation<=2;++generation) {r::Problem p;p.columns=n;p.a.assign(2*n*n,0.);p.b.assign(2*n,0.);for(int k=0;k<n;++k) {p.a[(2*k)*n+k]=generation;p.a[(2*k+1)*n+k]=-generation;}
      const double now=1.+(generation-1)*.01;const std::uint64_t revision=generation;frame.synchronize(generation,now,now,now+.05,{{10,2,revision,p},{20,2,revision,p}});EXPECT_TRUE(frame.families().empty());
      for(int group=0;group<3;++group) {std::vector<r::Query> queries;for(int leaf=0;leaf<2;++leaf) {std::vector<double> q(n,0.);q[0]=(group==1?-1.:1.)*(leaf+1);queries.push_back({leaf,revision,q,r::Interval(0.)});}
        const auto out=frame.solve(group,queries,[&](int leaf) {r::Oracle o;o.admitted=true;o.weights.assign(4*n,0.);o.weights[group==1?1:0]=static_cast<double>(leaf+1)/generation;o.point.assign(n,r::Interval(0.));return o;},now,end(),{},true,false,true);
        ASSERT_TRUE(out.tight);ASSERT_EQ(out.proofs.size(),2U);for(int leaf=0;leaf<2;++leaf) {const auto & proof=out.proofs[leaf];EXPECT_EQ(proof.rows,std::vector<int>({group==1?1:0}));EXPECT_EQ(proof.weights,std::vector<double>({static_cast<double>(leaf+1)/generation}));
          if(group==1) {EXPECT_EQ(proof.signed_weights,std::vector<double>({-static_cast<double>(leaf+1)/generation}));}else {EXPECT_TRUE(proof.signed_weights.empty());}}
        if(generation==1&&group==1) {saved=out;}
        if(generation==2) {ASSERT_EQ(saved.proofs.size(),2U);for(int leaf=0;leaf<2;++leaf) {EXPECT_EQ(saved.proofs[leaf].rows,std::vector<int>({1}));EXPECT_EQ(saved.proofs[leaf].weights,std::vector<double>({static_cast<double>(leaf+1)}));EXPECT_EQ(saved.proofs[leaf].signed_weights,std::vector<double>({-static_cast<double>(leaf+1)}));}}
      }
    }
  }
}
