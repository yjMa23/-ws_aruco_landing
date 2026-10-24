// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "dual.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <xmmintrin.h>
namespace p=aruco_precision_landing_cpp::dual_pivot_offline;
namespace d=aruco_precision_landing_cpp::demand_witness_offline;
namespace
{
d::Model model(int n=2) {return {42,2,7,{n,{},{}}};}
d::Clock::time_point end() {return d::Clock::now()+std::chrono::seconds(1);}
d::Query query(const d::Model & m,std::vector<double> q,double c=0.) {return {0,m.revision,std::move(q),p::I(c)};}
}
TEST(DirectionalDual,SevenDimensionalUnitBoxAllVertices)
{
  const auto m=model(7);p::Polytope poly(m,end());const std::vector<double> q={.1,-.2,.3,-.4,.5,-.6,.7};const auto r=poly.support(query(m,q,.01),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,2.81);EXPECT_LT(r.upper,2.81+1e-11);EXPECT_EQ(r.reason,"NUMERIC_STATIONARY");
  for(int mask=0;mask<128;++mask) {double value=.01;for(int k=0;k<7;++k) {value+=q[k]*((mask&(1<<k))?1.:-1.);}EXPECT_LE(value,r.upper);}
}
TEST(DirectionalDual,UnpairedRowTightensBothCoordinatesTogether)
{
  auto m=model();m.problem={2,{1.,1.},{.25}};const auto a=m.problem.a,b=m.problem.b;p::Polytope poly(m,end());const auto r=poly.support(query(m,{1.,1.}),end());ASSERT_TRUE(r.valid);EXPECT_LT(r.upper,.25+1e-12);EXPECT_GE(r.upper,.25);EXPECT_GT(r.initial_upper,1.99);EXPECT_FALSE(r.unitbox);EXPECT_EQ(m.problem.a,a);EXPECT_EQ(m.problem.b,b);EXPECT_NE(std::find(r.rows.begin(),r.rows.end(),0),r.rows.end());
}
TEST(DirectionalDual,NegativeQUsesActualOriginalAndUnitRows)
{
  auto m=model();m.problem={2,{-1.,-1.},{.125}};p::Polytope poly(m,end());const auto r=poly.support(query(m,{-1.,-1.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,.125);EXPECT_LT(r.upper,.125+1e-12);EXPECT_TRUE(std::all_of(r.weights.begin(),r.weights.end(),[](double w){return w>0.;}));
}
TEST(DirectionalDual,DuplicateDirectionAndAsymmetricNegativeRhs)
{
  auto m=model();m.problem={2,{1.,0.,1.,0.,-1.,0.},{.5,-.25,.75}};p::Polytope poly(m,end());const auto r=poly.support(query(m,{1.,0.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,-.25);EXPECT_LT(r.upper,-.25+1e-12);EXPECT_NE(std::find(r.rows.begin(),r.rows.end(),1),r.rows.end());
}
TEST(DirectionalDual,MultirowKnownOptimalPolygon)
{
  auto m=model();m.problem={2,{1.,0.,0.,1.,1.,1.},{.5,.5,.25}};p::Polytope poly(m,end());const auto r=poly.support(query(m,{2.,1.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,.75);EXPECT_LT(r.upper,.75+1e-12);EXPECT_GE(r.steps,2);
}
TEST(DirectionalDual,ZeroWidthDegeneracyRetainsNonnegativeProof)
{
  auto m=model();m.problem={2,{1.,0.,-1.,0.},{0.,0.}};p::Polytope poly(m,end());const auto r=poly.support(query(m,{1.,0.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,0.);EXPECT_LT(r.upper,1e-12);EXPECT_LE(r.steps,512);
}
TEST(DirectionalDual,NoFinitePivotIsNotPhysicalInfeasibilityProof)
{
  auto m=model();m.problem={2,{0.,0.},{-1.}};p::Polytope poly(m,end());const auto r=poly.support(query(m,{1.,0.}),end());ASSERT_TRUE(r.valid);EXPECT_EQ(r.reason,"NO_FINITE_PIVOT");EXPECT_TRUE(r.unitbox);EXPECT_GE(r.upper,1.);
}
TEST(DirectionalDual,ZeroQueryDoesNotClaimFeasibility)
{
  const auto m=model();p::Polytope poly(m,end());const auto r=poly.support(query(m,{0.,0.},.125),end());ASSERT_TRUE(r.valid);EXPECT_EQ(r.reason,"ZERO_QUERY");EXPECT_TRUE(r.rows.empty());EXPECT_GE(r.upper,.125);EXPECT_LT(r.upper,.125+1e-12);
}
TEST(DirectionalDual,BadProblemAndExpiredPreparation)
{
  auto m=model();m.problem.a={NAN};
  EXPECT_THROW(p::Polytope(m,end()),std::invalid_argument);
  const auto good=model();
  EXPECT_THROW(p::Polytope(good,d::Clock::now()),std::runtime_error);
}
TEST(DirectionalDual,WrongVersionNonfiniteWrongDimensionAndTimeout)
{
  const auto m=model();p::Polytope poly(m,end());auto q=query(m,{1.,0.});++q.revision;EXPECT_FALSE(poly.support(q,end()).valid);EXPECT_FALSE(poly.support(query(m,{NAN,0.}),end()).valid);EXPECT_FALSE(poly.support(query(m,{1.}),end()).valid);EXPECT_FALSE(poly.support(query(m,{1.,0.}),d::Clock::now()).valid);
}
TEST(DirectionalDual,RoundingAndFtzRejected)
{
  const auto m=model();const int mode=std::fegetround();std::fesetround(FE_UPWARD);
  EXPECT_THROW(p::Polytope(m,end()),std::runtime_error);std::fesetround(mode);const auto csr=_mm_getcsr();_mm_setcsr(csr|0x8040);
  EXPECT_THROW(p::Polytope(m,end()),std::runtime_error);_mm_setcsr(csr);
}
TEST(DirectionalDual,SubnormalAndOverflow)
{
  const auto m=model();p::Polytope poly(m,end());const double tiny=std::numeric_limits<double>::denorm_min();const auto r=poly.support(query(m,{tiny,0.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,tiny);EXPECT_LT(r.upper,1e-300);EXPECT_NE(r.reason,"ZERO_QUERY");EXPECT_FALSE(poly.support(query(m,{std::numeric_limits<double>::max(),std::numeric_limits<double>::max()}),end()).valid);
}
