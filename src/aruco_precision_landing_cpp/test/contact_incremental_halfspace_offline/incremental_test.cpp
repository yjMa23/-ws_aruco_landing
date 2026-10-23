// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "fixed_leaf.hpp"
#include <gtest/gtest.h>
#include <limits>
namespace s=aruco_precision_landing_cpp::reoptimized_support_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;
TEST(IncrementalSupport,NewCutAndStableBoxIndex)
{
  s::Session model(n::Problem{2,{},{}},{});const auto old=model.support({1.,1.});EXPECT_GE(old.final_bound,2.);
  model.append({2,{1.,1.},{.2}});const auto r=model.support({1.,1.});EXPECT_GE(r.final_bound,.2);
  EXPECT_LT(r.final_bound,.2+1e-12);EXPECT_EQ(model.initial_rows(),0);EXPECT_EQ(model.problem().b.size(),1u);
  bool found=false;for(int k=0;k<r.certificate.size;++k) {found|=r.certificate.rows[k]==4;}EXPECT_TRUE(found);
}
TEST(IncrementalSupport,InitialRowsWarmAndRepeatedCuts)
{
  s::Session model(n::Problem{1,{1.},{.8}},{});model.support({1.});model.append({1,{1.,1.,0.},{.6,.4,0.}});
  EXPECT_EQ(model.initial_rows(),1);const auto r=model.support({1.});EXPECT_LT(r.final_bound,.4+1e-12);
  EXPECT_GE(r.final_bound,.4);EXPECT_DOUBLE_EQ(model.problem().b[0],.8);
}
TEST(IncrementalSupport,InvalidAppendDoesNotChangeProblem)
{
  s::Session model(n::Problem{1,{1.},{.8}},{});model.support({1.});
  for(const auto & p:std::vector<n::Problem>{{2,{1.,0.},{0.}},{1,{}, {0.}},{1,{1.},{std::numeric_limits<double>::infinity()}}}) {
    EXPECT_THROW(model.append(p),std::invalid_argument);EXPECT_EQ(model.problem().b.size(),1u);
    EXPECT_DOUBLE_EQ(model.problem().b[0],.8);
  }
  model.append({1,{},{}});EXPECT_LT(model.support({1.}).final_bound,.8+1e-12);
}
TEST(IncrementalSupport,Exact2048RowsAndOverflowReject)
{
  s::Session model(n::Problem{1,{},{}},{});model.append({1,std::vector<double>(2048,0.),std::vector<double>(2048,1.)});
  EXPECT_THROW((model.append({1,{0.},{1.}})),std::invalid_argument);EXPECT_EQ(model.problem().b.size(),2048u);
}
TEST(IncrementalSupport,InconsistentNewRowNotAValidEmptyProof)
{
  s::Session model(n::Problem{1,{1.},{-.5}},{});model.append({1,{-1.},{-.5}});const auto r=model.support({1.});
  EXPECT_TRUE(r.backend_attempted);EXPECT_FALSE(r.backend.valid);EXPECT_FALSE(r.used_backend);
}
TEST(FixedLeaf,StableCausalCoordinatesAndAllDerivatives)
{
  f::FixedLeaf leaf(2,1000.,.1,.026);const auto before=leaf.spec();leaf.append(1000.05,.11,.026);
  EXPECT_DOUBLE_EQ(leaf.spec().reference,1015.);EXPECT_EQ(leaf.spec().scale,before.scale);
  EXPECT_EQ(leaf.initial_rows(),12);EXPECT_EQ(leaf.problem().b.size(),16u);EXPECT_EQ(leaf.samples(),2u);
  for(int d=0;d<3;++d) {for(double tau:{0.,.05,.25,1.}) {
      const auto q=leaf.direction(1000.05,tau,d);EXPECT_EQ(q.q.size(),7u);EXPECT_GE(q.pad,2e-10);
      EXPECT_TRUE(std::isfinite(leaf.support(q.q).final_bound));
    }}
}
TEST(FixedLeaf,AffineAndInvalidObservation)
{
  f::FixedLeaf leaf(0,1000.,.1,.02);EXPECT_EQ(leaf.spec().scale.size(),2u);EXPECT_EQ(leaf.initial_rows(),0);
  EXPECT_THROW(leaf.append(999.,0.,.02),std::invalid_argument);
  EXPECT_THROW(leaf.append(1001.,0.,0.),std::invalid_argument);
  EXPECT_EQ(leaf.samples(),1u);EXPECT_EQ(leaf.problem().b.size(),2u);
  EXPECT_THROW(leaf.direction(1002.,0.,0),std::invalid_argument);
  EXPECT_THROW(leaf.direction(1000.,1.01,0),std::invalid_argument);
}
