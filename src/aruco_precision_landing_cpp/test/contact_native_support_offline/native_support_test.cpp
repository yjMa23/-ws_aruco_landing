// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_support.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>
namespace a = aruco_precision_landing_cpp::native_support_offline;

TEST(NativeSupport, EmptyHalfspacesAndZeroDirection)
{
  a::Problem p{2,{},{}};auto r=a::solve(p,{.3,-.7},false);ASSERT_TRUE(r.valid);EXPECT_GE(r.certified_bound,1.);EXPECT_LT(r.certified_bound,1.+1e-7);
  r=a::solve(p,{0.,0.},false);ASSERT_TRUE(r.valid);EXPECT_GE(r.certified_bound,0.);EXPECT_LT(r.certified_bound,1e-12);
}
TEST(NativeSupport, TruncatedSimplexAndThinSet)
{
  a::Problem p{2,{1.,1.,-1.,0.,0.,-1.},{.5,0.,0.}};auto r=a::solve(p,{1.,2.},false);ASSERT_TRUE(r.valid);EXPECT_GE(r.certified_bound,1.);EXPECT_LT(r.certified_bound,1.+1e-7);
  p={1,{1.,-1.},{1e-8,1e-8}};r=a::solve(p,{1.},false);ASSERT_TRUE(r.valid);EXPECT_GE(r.certified_bound,1e-8);EXPECT_LT(r.certified_bound,2e-8);
}
TEST(NativeSupport, PhaseSeparationAndNoFalsePrune)
{
  a::Problem p{1,{1.,-1.},{-.25,-.25}};auto r=a::solve(p,{},true);ASSERT_TRUE(r.valid);EXPECT_GT(r.certified_bound,.249999);EXPECT_LE(r.certified_bound,.25);
  p.b={.25,.25};r=a::solve(p,{},true);ASSERT_TRUE(r.valid);EXPECT_LE(r.certified_bound,-.25);
}
TEST(NativeSupport, ArbitraryDualResidualAndNegativeClamp)
{
  a::Problem p{1,{1.},{.5}};EXPECT_GE(a::certify(p,{0.},{1.},false),1.);EXPECT_GE(a::certify(p,{-1.},{1.},false),1.);EXPECT_GE(a::certify(p,{1.},{1.},false),.5);
  EXPECT_THROW(a::certify(p,{0.},{},true),std::runtime_error);
  EXPECT_THROW(a::certify(p,{NAN},{1.},false),std::invalid_argument);
}
TEST(NativeSupport, InvalidInputRejectedBeforeBackend)
{
  for(auto p:std::vector<a::Problem>{{0,{},{}},{8,{},{}},{2,{1.},{0.}},{1,{NAN},{0.}},{1,{1.},{INFINITY}},{1,std::vector<double>(2049,1.),std::vector<double>(2049,1.)}}) {EXPECT_THROW(a::solve(p,{},true),std::invalid_argument);}
  a::Problem p{1,{}, {}};
  EXPECT_THROW(a::solve(p,{},true),std::invalid_argument);
  EXPECT_THROW(a::solve(p,{},false),std::invalid_argument);
  EXPECT_THROW(a::solve(p,{INFINITY},false),std::invalid_argument);
}
TEST(NativeSupport, DegenerateClosedFeasibleSet)
{
  a::Problem p{1,{1.,-1.},{0.,0.}};auto r=a::solve(p,{1.},false);ASSERT_TRUE(r.valid);EXPECT_GE(r.certified_bound,0.);EXPECT_LT(r.certified_bound,1e-7);
  r=a::solve(p,{},true);ASSERT_TRUE(r.valid);EXPECT_LE(r.certified_bound,0.);
}
TEST(NativeSupport, CertificateOverflowAndMalformedDual)
{
  const double large=std::numeric_limits<double>::max();a::Problem p{1,{large},{large}};
  EXPECT_THROW(a::certify(p,{large},{1.},false),std::runtime_error);
  EXPECT_THROW(a::certify(p,{}, {1.},false),std::invalid_argument);
  EXPECT_THROW(a::certify(p,{1.},{1.},true),std::invalid_argument);
}
