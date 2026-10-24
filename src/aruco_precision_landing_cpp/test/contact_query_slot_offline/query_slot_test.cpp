// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "query_slot.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <fstream>
#include <cmath>
namespace q=aruco_precision_landing_cpp::query_slot_offline;
using aruco_precision_landing_cpp::native_support_offline::Problem;
Problem initial() {return {2,{1.,0.,0.,1.},{.5,.75}};}
TEST(QuerySlot,FirstSolveThenCachedDirectionChange)
{
  q::Support s(initial());const auto first=s.support(0,{1.,1.});EXPECT_TRUE(first.used_fallback);EXPECT_NEAR(first.upper,1.25,1e-8);
  const auto second=s.support(0,{1.1,.9});EXPECT_TRUE(second.cached);EXPECT_NEAR(second.upper,1.225,1e-8);EXPECT_EQ(second.new_rows_checked,0u);
}
TEST(QuerySlot,NonbindingAppendChecksOnlyNewRows)
{
  q::Support s(initial());s.support(1,{1.,1.});s.append({2,{1.,0.},{.6}});auto r=s.support(1,{1.,1.});EXPECT_TRUE(r.cached);EXPECT_EQ(r.new_rows_checked,1u);EXPECT_NEAR(r.upper,1.25,1e-8);EXPECT_EQ(s.support(1,{1.,1.}).new_rows_checked,0u);
}
TEST(QuerySlot,BindingAppendRetightens)
{
  q::Support s(initial());s.support(0,{1.,1.});s.append({2,{1.,0.},{.25}});auto r=s.support(0,{1.,1.});EXPECT_TRUE(r.used_fallback);EXPECT_NEAR(r.upper,1.,1e-8);EXPECT_TRUE(s.support(0,{1.,1.}).cached);
}
TEST(QuerySlot,DirectionAcrossDualConeAndSeparateSlots)
{
  q::Support s(initial());s.support(0,{1.,1.});auto r=s.support(0,{-1.,-1.});EXPECT_TRUE(r.used_fallback);EXPECT_NEAR(r.upper,2.,1e-8);EXPECT_TRUE(s.support(0,{-1.,-1.}).cached);EXPECT_TRUE(s.support(17,{1.,1.}).used_fallback);
}
TEST(QuerySlot,InvalidAppendAndDirectionAreAtomic)
{
  q::Support s(initial());s.support(0,{1.,1.});auto a=s.augmented_problem();
  EXPECT_THROW(s.append((Problem{3,{1.,0.,0.},{.1}})),std::invalid_argument);EXPECT_EQ(s.augmented_problem().a,a.a);EXPECT_EQ(s.augmented_problem().b,a.b);EXPECT_TRUE(s.support(0,{1.,1.}).cached);
  EXPECT_THROW(s.support(22,{1.,1.}),std::invalid_argument);
  EXPECT_THROW(s.support(0,{1.}),std::invalid_argument);
  EXPECT_THROW(s.support(0,{std::numeric_limits<double>::quiet_NaN(),1.}),std::invalid_argument);
}
TEST(QuerySlot,EveryDirectionStillHasOriginalResidualCertificate)
{
  q::Support s(initial());for(int k=0;k<50;++k) {
    const std::vector<double> direction{1.+k*.01,1.-k*.005};auto r=s.support(k%18,direction);EXPECT_GE(r.upper,direction[0]*.5+direction[1]*.75);EXPECT_NEAR(r.upper,direction[0]*.5+direction[1]*.75,1e-8);
  }
}

TEST(QuerySlot,BackendOptimumBecomesSlotBasis)
{
  std::ifstream input("fixtures/backend_matrix0.txt");ASSERT_TRUE(input.good());
  Problem p;int m;input>>p.columns>>m;ASSERT_EQ(p.columns,7);ASSERT_GT(m,0);
  p.a.resize(m*p.columns);p.b.resize(m);std::vector<double> first(p.columns),next(p.columns);
  for(auto * v:{&p.a,&p.b,&first,&next}) {for(double & value:*v) {input>>value;}}
  ASSERT_FALSE(input.fail());q::Support solver(p);const auto initial=solver.support(1,first);
  ASSERT_TRUE(initial.fallback.backend_attempted);ASSERT_TRUE(initial.fallback.backend.valid);EXPECT_TRUE(initial.backend_basis_prepared);
  const auto continued=solver.support(1,next);EXPECT_TRUE(continued.cached);
  EXPECT_FALSE(continued.used_fallback);
}

TEST(QuerySlot,PrimeValidatesAllCurrentRows)
{
  q::Support s(initial());EXPECT_FALSE(s.prime(21,{2,4}));
  EXPECT_FALSE(s.prime(21,{0,0}));EXPECT_TRUE(s.prime(21,{0,1}));
  EXPECT_TRUE(s.support(21,{1.,1.}).cached);
  EXPECT_FALSE(s.prime(21,{-1,1}));EXPECT_TRUE(s.support(21,{1.,1.}).cached);
  EXPECT_THROW(s.prime(22,{0,1}),std::invalid_argument);
}

TEST(QuerySlot,BindingAppendUsesOwnBackendBasis)
{
  std::ifstream input("fixtures/backend_matrix0.txt");ASSERT_TRUE(input.good());
  Problem p;int m;input>>p.columns>>m;p.a.resize(m*p.columns);p.b.resize(m);
  std::vector<double> direction(p.columns),unused(p.columns);
  for(auto * v:{&p.a,&p.b,&direction,&unused}) {for(double & value:*v) {input>>value;}}
  ASSERT_FALSE(input.fail());q::Support solver(p);const auto first=solver.support(1,direction);
  ASSERT_TRUE(first.backend_basis_prepared);
  solver.append({p.columns,direction,{.0240339665426005}});
  const auto next=solver.support(1,direction);
  std::cout<<"binding append stop="<<static_cast<int>(next.fallback.stop)
           <<" pivots="<<next.fallback.pivots<<" backend="<<next.fallback.backend_attempted<<'\n';
  EXPECT_TRUE(next.used_fallback);EXPECT_FALSE(next.fallback.backend_attempted);
  EXPECT_LE(next.upper,.0240339665426005+1e-9);
}

TEST(QuerySlot,ChangedDirectionWalksFromFeasibleVertex)
{
  Problem p;p.columns=2;
  for(int k=0;k<12;++k) {
    const double angle=2.*std::acos(-1.)*k/12.;
    p.a.push_back(std::cos(angle));p.a.push_back(std::sin(angle));p.b.push_back(.8);
  }
  q::Support solver(p);solver.support(0,{1.,.01});const auto next=solver.support(0,{1.,-.01});
  std::cout<<"direction change initial="<<next.fallback.initial<<" pivots="<<next.fallback.pivots
           <<" backend="<<next.fallback.backend_attempted<<'\n';
  EXPECT_TRUE(next.used_fallback);EXPECT_EQ(next.fallback.initial,3);
  EXPECT_EQ(next.fallback.pivots,1);EXPECT_FALSE(next.fallback.backend_attempted);
  EXPECT_NEAR(next.upper,.8+.008*(2.-std::sqrt(3.)),1e-12);
}
TEST(QuerySlot,TightenedBasisRhsRecomputesCachedVertexAndChecksAllRows)
{
  q::Support s(initial());s.support(0,{1.,1.});s.support(1,{-1.,1.});
  const auto matrix=s.augmented_problem().a;s.tighten_bounds({0},{.25});
  EXPECT_EQ(s.augmented_problem().a,matrix);const auto r=s.support(0,{1.,1.});
  EXPECT_TRUE(r.cached);EXPECT_EQ(r.new_rows_checked,s.augmented_problem().b.size());
  EXPECT_NEAR(r.upper,1.,1e-12);EXPECT_NEAR(s.support(1,{-1.,1.}).upper,1.75,1e-12);
  EXPECT_EQ(s.support(0,{1.,1.}).new_rows_checked,0u);
}
TEST(QuerySlot,TightenedNonbasisAppendedRowInvalidatesOldVertex)
{
  q::Support s(initial());s.support(0,{1.,1.});s.append({2,{1.,1.},{1.4}});
  ASSERT_TRUE(s.support(0,{1.,1.}).cached);s.tighten_bounds({2},{.8});
  EXPECT_DOUBLE_EQ(s.augmented_problem().b[6],.8);
  for(int i=2;i<6;++i) {EXPECT_DOUBLE_EQ(s.augmented_problem().b[i],1.);}
  const auto r=s.support(0,{1.,1.});EXPECT_TRUE(r.used_fallback);EXPECT_FALSE(r.cached);
  EXPECT_NEAR(r.upper,.8,1e-12);EXPECT_TRUE(s.support(0,{1.,1.}).cached);
  s.append({2,{1.,0.},{.1}});EXPECT_NEAR(s.support(0,{1.,0.}).upper,.1,1e-12);
}
TEST(QuerySlot,InvalidRhsUpdatePreservesProblemAndPreparedSlots)
{
  q::Support s(initial());s.support(0,{1.,1.});const auto old=s.augmented_problem();
  EXPECT_THROW(s.tighten_bounds({0},{.25,.5}),std::invalid_argument);
  EXPECT_THROW(s.tighten_bounds({0,0},{.25,.2}),std::invalid_argument);
  EXPECT_THROW(s.tighten_bounds({-1},{.2}),std::invalid_argument);
  EXPECT_THROW(s.tighten_bounds({2},{.2}),std::invalid_argument);
  EXPECT_THROW(s.tighten_bounds({0,1},{.25,.8}),std::invalid_argument);
  EXPECT_THROW(s.tighten_bounds({0},{std::numeric_limits<double>::quiet_NaN()}),std::invalid_argument);
  EXPECT_THROW(s.tighten_bounds({0},{-std::numeric_limits<double>::infinity()}),std::invalid_argument);
  EXPECT_EQ(s.augmented_problem().a,old.a);EXPECT_EQ(s.augmented_problem().b,old.b);
  EXPECT_TRUE(s.support(0,{1.,1.}).cached);EXPECT_EQ(s.support(0,{1.,1.}).new_rows_checked,0u);
  s.tighten_bounds({},{});EXPECT_EQ(s.support(0,{1.,1.}).new_rows_checked,0u);
}

TEST(QuerySlot,NumericProposalIsOwnedAndRequiresCurrentFullCheck)
{
  q::Support s(initial());EXPECT_TRUE(s.numeric_point(0).empty());s.support(0,{1.,1.});
  auto point=s.numeric_point(0);ASSERT_EQ(point.size(),2u);point[0]=9.;EXPECT_NE(s.numeric_point(0)[0],9.);
  s.append({2,{1.,0.},{.6}});EXPECT_TRUE(s.numeric_point(0).empty());s.support(0,{1.,1.});EXPECT_EQ(s.numeric_point(0).size(),2u);
}
TEST(QuerySlot,RhsChangeClearsNumericProposalUntilActualSupport)
{
  q::Support s(initial());s.support(0,{1.,1.});s.tighten_bounds({0},{.25});EXPECT_TRUE(s.numeric_point(0).empty());
  s.support(0,{1.,1.});const auto point=s.numeric_point(0);ASSERT_EQ(point.size(),2u);EXPECT_NEAR(point[0],.25,1e-9);
  EXPECT_THROW(s.numeric_point(22),std::invalid_argument);
}
