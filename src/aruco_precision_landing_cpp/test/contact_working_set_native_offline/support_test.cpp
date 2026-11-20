// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "support.hpp"
#include <gtest/gtest.h>
namespace w=aruco_precision_landing_cpp::working_set_native_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
namespace
{
n::Problem box(int k) {n::Problem p{k,{},{}};for(int j=0;j<k;++j) {for(int s:{1,-1}) {for(int a=0;a<k;++a) {p.a.push_back(a==j?s:0.);}p.b.push_back(.5);}}return p;}
auto solve(w::Session & s,const std::vector<double> & q,double now=10.) {return s.support(q,2,1,now,w::Clock::now()+std::chrono::seconds(1));}
}
TEST(WorkingSet, SamePRepeatedDirectionsRetainOnlyOriginalWorkingRows)
{w::Session s(box(2),2,1,10.);auto a=solve(s,{1.,1.});ASSERT_TRUE(a.valid)<<a.reason;EXPECT_NEAR(a.upper,1.,1e-8);EXPECT_EQ(a.full_scans,2);EXPECT_EQ(a.scan_row_tests,16u);EXPECT_EQ(a.numeric_checks,1);auto b=solve(s,{-1.,-1.});ASSERT_TRUE(b.valid)<<b.reason;EXPECT_NEAR(b.upper,1.,1e-8);for(double x:b.weights) {EXPECT_GE(x,0.);}EXPECT_FALSE(b.steps.empty());}
TEST(WorkingSet, SevenDimensionalOriginalLPAndResidualAgree)
{auto p=box(7);std::vector<double> q(7,1.);w::Session s(p,2,1,10.);auto a=solve(s,q);ASSERT_TRUE(a.valid)<<a.reason;const auto original=n::solve(p,q,false);ASSERT_TRUE(original.valid);EXPECT_NEAR(a.upper,3.5,1e-8);EXPECT_LE(a.upper,original.certified_bound+1e-8);EXPECT_EQ(a.residual.size(),7u);}
TEST(WorkingSet, SlantedFacesRequireFullPScanAndStayCertified)
{auto p=box(2);p.a.insert(p.a.end(),{1.,1.,-1.,-1.});p.b.insert(p.b.end(),{.2,.3});w::Session s(p,2,1,10.);auto a=solve(s,{1.,1.});ASSERT_TRUE(a.valid)<<a.reason;EXPECT_NEAR(a.upper,.2,1e-8);bool found=false;for(const auto & step:a.steps) {for(int i:step.rows) {found|=i==4;}}EXPECT_TRUE(found);}
TEST(WorkingSet, ActualNativeInfeasibilityIsRetainedAndLatches)
{n::Problem p{2,{1.,0.},{-2.}};w::Session s(p,2,1,10.);auto a=solve(s,{1.,1.});EXPECT_FALSE(a.valid);ASSERT_FALSE(a.steps.empty());EXPECT_FALSE(a.steps.back().raw.valid);auto b=solve(s,{-1.,-1.});EXPECT_FALSE(b.valid);EXPECT_TRUE(b.steps.empty());}
TEST(WorkingSet, StaleBackwardWrongContextAndNonfiniteNeverReachNative)
{for(int kind=0;kind<5;++kind) {w::Session s(box(2),2,1,10.);auto q=std::vector<double>{1.,1.};if(kind==4) {q[0]=std::numeric_limits<double>::quiet_NaN();}auto a=s.support(q,kind==2?3:2,kind==3?2:1,kind==0?10.051:kind==1?9.:10.,w::Clock::now()+std::chrono::seconds(1));EXPECT_FALSE(a.valid);EXPECT_TRUE(a.steps.empty());EXPECT_FALSE(s.healthy());}}
TEST(WorkingSet, CPUDeadlineAndBadShapeFailClosed)
{w::Session s(box(2),2,1,10.);auto a=s.support({1.,1.},2,1,10.,w::Clock::now());EXPECT_FALSE(a.valid);EXPECT_TRUE(a.steps.empty());auto p=box(2);p.a.pop_back();EXPECT_THROW(w::Session(p,2,1,10.),std::invalid_argument);}
