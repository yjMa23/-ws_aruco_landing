// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_query_slot_offline/query_slot.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
namespace q=aruco_precision_landing_cpp::query_slot_offline;
using aruco_precision_landing_cpp::native_support_offline::Problem;
Problem cube(int n)
{
  Problem p;p.columns=n;
  for(int j=0;j<n;++j) {for(int k=0;k<n;++k) {p.a.push_back(j==k?1.:0.);}p.b.push_back(.5);}
  return p;
}
std::vector<double> direction(int n,double x) {return std::vector<double>(n,x);}
void same(const q::Result & a,const q::Result & b)
{
  EXPECT_DOUBLE_EQ(a.upper,b.upper);EXPECT_EQ(a.cached,b.cached);EXPECT_EQ(a.used_fallback,b.used_fallback);
  EXPECT_EQ(a.certificate.size,b.certificate.size);EXPECT_EQ(a.certificate.rows,b.certificate.rows);
  EXPECT_EQ(a.certificate.weights,b.certificate.weights);EXPECT_EQ(a.fallback.initial,b.fallback.initial);
  EXPECT_EQ(a.fallback.pivots,b.fallback.pivots);EXPECT_EQ(a.fallback.stop,b.fallback.stop);
  EXPECT_EQ(a.fallback.backend_attempted,b.fallback.backend_attempted);
}
TEST(FeasibleBasis,ColdNoWarmKeepsOriginalFallback)
{
  for(int n:{2,7}) {q::Support a(cube(n)),b(cube(n));const auto old=a.support(0,direction(n,1.));const auto x=b.support(0,direction(n,1.),true);
    same(old,x);EXPECT_TRUE(x.transfer_checked);EXPECT_FALSE(x.transferred);}
}
TEST(FeasibleBasis,OtherDirectionSameSessionWarmSelectsPrimal)
{
  for(int n:{2,7}) {q::Support a(cube(n)),b(cube(n));a.support(0,direction(n,1.));b.support(0,direction(n,1.));
    const auto old=a.support(1,direction(n,-1.));const auto x=b.support(1,direction(n,-1.),true);
    EXPECT_TRUE(x.transfer_checked);EXPECT_TRUE(x.transferred);EXPECT_EQ(x.fallback.initial,3);
    EXPECT_NE(old.fallback.initial,3);EXPECT_NEAR(old.upper,x.upper,1e-12);EXPECT_NEAR(x.upper,n,1e-12);}
}
TEST(FeasibleBasis,OwnCachedAndOwnPrimalAlwaysWin)
{
  for(int n:{2,7}) {q::Support a(cube(n)),b(cube(n));a.support(0,direction(n,1.));b.support(0,direction(n,1.));
    auto x=b.support(0,direction(n,2.),true);same(a.support(0,direction(n,2.)),x);EXPECT_TRUE(x.cached);EXPECT_FALSE(x.transfer_checked);
    x=b.support(0,direction(n,-1.),true);same(a.support(0,direction(n,-1.)),x);EXPECT_EQ(x.fallback.initial,3);EXPECT_FALSE(x.transfer_checked);}
}
TEST(FeasibleBasis,BindingAppendRejectsInfeasibleGlobalWarm)
{
  for(int n:{2,7}) {q::Support a(cube(n)),b(cube(n));a.support(0,direction(n,1.));b.support(0,direction(n,1.));
    Problem face{n,std::vector<double>(n,0.),{.25}};face.a[0]=1.;a.append(face);b.append(face);
    const auto old=a.support(1,direction(n,-1.));const auto x=b.support(1,direction(n,-1.),true);
    same(old,x);EXPECT_TRUE(x.transfer_checked);EXPECT_FALSE(x.transferred);}
}
TEST(FeasibleBasis,NonbindingAppendAndBasisRhsRecomputeFullWarm)
{
  for(int n:{2,7}) {q::Support s(cube(n));s.support(0,direction(n,1.));Problem face{n,std::vector<double>(n,0.),{.75}};face.a[0]=1.;s.append(face);
    s.tighten_bounds({0},{.25});const auto x=s.support(1,direction(n,-1.),true);
    EXPECT_TRUE(x.transferred);EXPECT_EQ(x.fallback.initial,3);EXPECT_NEAR(x.upper,n,1e-12);EXPECT_FALSE(s.numeric_point(1).empty());}
}
TEST(FeasibleBasis,NonbasisRhsRejectsOldWarmAfterCompleteCheck)
{
  for(int n:{2,7}) {auto p=cube(n);p.a.insert(p.a.end(),n,1.);p.b.push_back(n*.75);q::Support a(p),b(p);a.support(0,direction(n,1.));b.support(0,direction(n,1.));
    a.tighten_bounds({n},{.25});b.tighten_bounds({n},{.25});auto x=b.support(1,direction(n,-1.),true);same(a.support(1,direction(n,-1.)),x);EXPECT_FALSE(x.transferred);}
}
TEST(FeasibleBasis,DefaultAndExplicitFalseRemainIdentical)
{
  for(int n:{2,7}) {q::Support a(cube(n)),b(cube(n));for(int i=0;i<50;++i) {auto v=direction(n,i%3?-1.:1.);v[0]*=1.+i*.01;same(a.support(i%22,v),b.support(i%22,v,false));}}
}
TEST(FeasibleBasis,InvalidInputIsAtomicAndCannotBorrowAcrossObjects)
{
  for(int n:{2,7}) {q::Support a(cube(n)),b(cube(n));a.support(0,direction(n,1.));
    EXPECT_FALSE(a.prime(1,std::vector<int>(n,0)));EXPECT_FALSE(a.prime(1,{-1}));EXPECT_FALSE(a.prime(1,{}));
    const auto old=a.augmented_problem();auto v=direction(n,1.);v[0]=std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(a.support(1,v,true),std::invalid_argument);
    EXPECT_THROW(a.support(22,direction(n,1.),true),std::invalid_argument);
    EXPECT_THROW(a.tighten_bounds({0},{std::numeric_limits<double>::infinity()}),std::invalid_argument);
    EXPECT_EQ(a.augmented_problem().a,old.a);EXPECT_EQ(a.augmented_problem().b,old.b);
    EXPECT_TRUE(a.support(0,direction(n,1.),true).cached);EXPECT_FALSE(b.support(1,direction(n,-1.),true).transferred);}
}
