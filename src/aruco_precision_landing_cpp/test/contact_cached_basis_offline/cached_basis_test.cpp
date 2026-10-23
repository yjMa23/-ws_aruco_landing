// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cached_basis.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace a=aruco_precision_landing_cpp::cached_basis_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
TEST(CachedBasis, BoxAndZeroRows)
{
  a::Cache cache(n::Problem{2,{},{}},{});EXPECT_EQ(cache.bases(),0u);
  EXPECT_GE(cache.support({-.25,2.}).bound,2.25);
  EXPECT_LT(cache.support({-.25,2.}).bound,2.25+1e-13);
}
TEST(CachedBasis, ObliqueSupportAndNegativeWeights)
{
  n::Problem p{2,{1.,1.,1.,-1.,-1.,0.},{.2,.4,.9}};
  a::Cache cache(p,{{2.,1.,0.}});ASSERT_EQ(cache.bases(),1u);
  auto r=cache.support({3.,1.});EXPECT_GE(r.bound,.8);EXPECT_LT(r.bound,.8+1e-13);
  r=cache.support({-3.,-1.});EXPECT_GE(r.bound,2.8);EXPECT_LT(r.bound,4.+1e-13);
  for(int i=0;i<r.size;++i) {EXPECT_GE(r.weights[i],0.);}
}
TEST(CachedBasis, DuplicateAndRankDeficient)
{
  a::Cache duplicate(n::Problem{1,{1.,-1.},{.2,.3}},{{1.,0.},{1.,0.}});
  EXPECT_EQ(duplicate.bases(),1u);
  a::Cache rank(n::Problem{2,{1.,1.,2.,2.},{.2,.4}},{{1.,1.}});
  EXPECT_EQ(rank.bases(),0u);EXPECT_GE(rank.support({1.,2.}).bound,3.);
}
TEST(CachedBasis, OwnsOriginalProblem)
{
  n::Problem p{1,{1.},{.2}};a::Cache cache(p,{{1.}});p.a[0]=-1.;p.b[0]=.9;
  EXPECT_GE(cache.support({1.}).bound,.2);EXPECT_LT(cache.support({1.}).bound,.2+1e-14);
}
TEST(CachedBasis, ResidualCorrectsInexactInverse)
{
  n::Problem p{2,{.1,.3,.7,.9},{.2,.4}};a::Cache cache(p,{{1.,1.}});
  for(const auto & q:std::vector<std::vector<double>>{{.8,1.2},{-.8,-1.2},{.125,-.8}}) {
    const auto r=cache.support(q);
    for(int x=-10;x<=10;++x) {for(int y=-10;y<=10;++y) {
      const double u=x/10.,v=y/10.;if(.1*u+.3*v<=.2 && .7*u+.9*v<=.4)
      {EXPECT_GE(r.bound,q[0]*u+q[1]*v-1e-15);}
    }}
  }
}
TEST(CachedBasis, InvalidShapesAndSeeds)
{
  EXPECT_THROW((a::Cache(n::Problem{0,{},{}},{})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{8,{},{}},{})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{2,{1.},{0.}},{})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{1,{1.},{0.}},{{-1.}})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{1,{1.},{0.}},{{}})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{1,{},{}},std::vector<std::vector<double>>(7))),std::invalid_argument);
}
TEST(CachedBasis, NonfiniteAndOverflowRejected)
{
  const double inf=std::numeric_limits<double>::infinity(),nan=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((a::Cache(n::Problem{1,{inf},{0.}},{})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{1,{1.},{nan}},{})),std::invalid_argument);
  EXPECT_THROW((a::Cache(n::Problem{1,{1.},{0.}},{{nan}})),std::invalid_argument);
  const a::Cache cache(n::Problem{2,{},{}},{});
  EXPECT_THROW(cache.support({inf,0.}),std::invalid_argument);
  EXPECT_THROW(cache.support({1.}),std::invalid_argument);
  EXPECT_THROW(cache.support({std::numeric_limits<double>::max(),std::numeric_limits<double>::max()}),std::runtime_error);
}
