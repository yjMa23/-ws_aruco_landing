// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "paired.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <xmmintrin.h>
namespace p=aruco_precision_landing_cpp::paired_basis_offline;
namespace d=aruco_precision_landing_cpp::demand_witness_offline;
namespace
{
d::Model model(int n=2) {return {42,2,7,{n,{},{}}};}
d::Clock::time_point end() {return d::Clock::now()+std::chrono::seconds(1);}
d::Query query(const d::Model & m,std::vector<double> q,double c=0.) {return {0,m.revision,std::move(q),p::I(c)};}
}
TEST(PairedBasis,NegativeCoefficientIsCarriedByExactOppositeRow)
{
  const auto m=model();p::Basis basis(m,end());ASSERT_TRUE(basis.preparation().ready);const auto r=basis.support(query(m,{-.7,.3}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,1.);EXPECT_LT(r.upper,1.+1e-12);bool negative=false;
  for(std::size_t k=0;k<r.signed_coefficients.size();++k) {if(r.signed_coefficients[k]<0.) {negative=true;EXPECT_NE(std::find(r.rows.begin(),r.rows.end(),basis.preparation().pairs[k][1]),r.rows.end());}}
  EXPECT_TRUE(negative);EXPECT_TRUE(std::all_of(r.weights.begin(),r.weights.end(),[](double w){return w>0.;}));
}
TEST(PairedBasis,AsymmetricOriginalRowsAndUnpairedConstraintRemainUnchanged)
{
  auto m=model();m.problem={2,{1.,0.,-1.,0.,0.,1.,0.,-1.,1.,1.},{.25,.75,.5,.5,.1}};const auto a=m.problem.a,b=m.problem.b;p::Basis basis(m,end());const auto r=basis.support(query(m,{-2.,1.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,2.);EXPECT_LT(r.upper,2.+1e-12);EXPECT_EQ(m.problem.a,a);EXPECT_EQ(m.problem.b,b);
}
TEST(PairedBasis,DuplicateDirectionUsesTightestOriginalRhs)
{
  auto m=model();m.problem={2,{1.,0.,1.,0.,-1.,0.},{.2,.1,.4}};p::Basis basis(m,end());const auto r=basis.support(query(m,{1.,0.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,.1);EXPECT_LT(r.upper,.1+1e-12);EXPECT_NE(std::find(r.rows.begin(),r.rows.end(),1),r.rows.end());EXPECT_EQ(std::find(r.rows.begin(),r.rows.end(),0),r.rows.end());
}
TEST(PairedBasis,SevenDimensionalKnownUnitBoxSupportAndAllVertices)
{
  const auto m=model(7);p::Basis basis(m,end());const std::vector<double> q={.1,-.2,.3,-.4,.5,-.6,.7};const auto r=basis.support(query(m,q,.01),end());ASSERT_TRUE(r.valid);EXPECT_EQ(r.rows.size(),7);EXPECT_GE(r.upper,2.81);EXPECT_LT(r.upper,2.81+1e-11);
  for(int mask=0;mask<128;++mask) {double value=.01;for(int k=0;k<7;++k) {value+=q[k]*((mask&(1<<k))?1.:-1.);}EXPECT_LE(value,r.upper);}
}
TEST(PairedBasis,NonpositivePairWidthIsExplicitUnitBoxFallback)
{
  auto m=model();m.problem={2,{1.,0.,-1.,0.},{-1.,-1.}};p::Basis basis(m,end());EXPECT_FALSE(basis.preparation().ready);EXPECT_EQ(basis.preparation().reason,"PAIR_SCALE");const auto r=basis.support(query(m,{.2,-.3}),end());ASSERT_TRUE(r.valid);EXPECT_TRUE(r.unitbox);EXPECT_TRUE(r.rows.empty());EXPECT_GE(r.upper,.5);EXPECT_LT(r.upper,.5+1e-12);
}
TEST(PairedBasis,ZeroWidthAlsoPreservesExplicitFallback)
{
  auto m=model();m.problem={2,{1.,0.,-1.,0.},{0.,0.}};p::Basis basis(m,end());EXPECT_FALSE(basis.preparation().ready);const auto r=basis.support(query(m,{.2,.3}),end());EXPECT_TRUE(r.valid);EXPECT_TRUE(r.unitbox);
}
TEST(PairedBasis,BadProblemAndExpiredPreparationReject)
{
  auto m=model();m.problem.a={NAN};EXPECT_THROW(p::Basis(m,end()),std::invalid_argument);const auto good=model();
  EXPECT_THROW(p::Basis(good,d::Clock::now()),std::runtime_error);
}
TEST(PairedBasis,WrongVersionNonfiniteAndExpiredQueryReject)
{
  const auto m=model();p::Basis basis(m,end());auto q=query(m,{1.,0.});++q.revision;EXPECT_FALSE(basis.support(q,end()).valid);EXPECT_FALSE(basis.support(query(m,{NAN,0.}),end()).valid);EXPECT_FALSE(basis.support(query(m,{1.,0.}),d::Clock::now()).valid);EXPECT_FALSE(basis.support(query(m,{1.}),end()).valid);
}
TEST(PairedBasis,RoundingAndFtzAreRejected)
{
  const auto m=model();const int rounding=std::fegetround();std::fesetround(FE_UPWARD);EXPECT_THROW(p::Basis(m,end()),std::runtime_error);std::fesetround(rounding);const auto csr=_mm_getcsr();_mm_setcsr(csr|0x8040);
  EXPECT_THROW(p::Basis(m,end()),std::runtime_error);_mm_setcsr(csr);
}
TEST(PairedBasis,SubnormalResidualIsCompensatedAndOverflowIsNotAccepted)
{
  const auto m=model();p::Basis basis(m,end());const double tiny=std::numeric_limits<double>::denorm_min();const auto r=basis.support(query(m,{tiny,0.}),end());ASSERT_TRUE(r.valid);EXPECT_GE(r.upper,tiny);EXPECT_LT(r.upper,1e-300);EXPECT_FALSE(basis.support(query(m,{std::numeric_limits<double>::max(),std::numeric_limits<double>::max()}),end()).valid);
}
