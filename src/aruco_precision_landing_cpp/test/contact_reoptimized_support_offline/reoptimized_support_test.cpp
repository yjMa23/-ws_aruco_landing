// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "reoptimized_support.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace a=aruco_precision_landing_cpp::reoptimized_support_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
TEST(ReoptimizedSupport, BoxSignsAndZero)
{
  a::Session solver(n::Problem{2,{},{}},{});
  for(const auto & q:std::vector<std::vector<double>>{{1.,2.},{-1.,2.},{-1.,-2.}}) {
    const auto r=solver.support(q);EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
    EXPECT_GE(r.certificate.bound,3.);EXPECT_LT(r.certificate.bound,3.+1e-12);
  }
  EXPECT_EQ(solver.support({0.,0.}).stop,a::Stop::kZero);
}
TEST(ReoptimizedSupport, ObliqueFaceChanges)
{
  a::Session solver(n::Problem{2,{1.,1.,1.,-1.,-1.,0.},{.2,.4,.9}},{});
  auto r=solver.support({3.,1.});EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
  EXPECT_GE(r.certificate.bound,.8);EXPECT_LT(r.certificate.bound,.8+1e-12);
  r=solver.support({-3.,-1.});EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
  EXPECT_GE(r.certificate.bound,3.7-1e-14);EXPECT_LT(r.certificate.bound,3.7+1e-12);
}
TEST(ReoptimizedSupport, DuplicateAndDegenerateRows)
{
  a::Session solver(n::Problem{2,{1.,0.,1.,0.,0.,1.,0.,0.},{.2,.2,.3,1.}},{{1.,0.,1.,0.}});
  const auto r=solver.support({1.,1.});EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
  EXPECT_GE(r.certificate.bound,.5);EXPECT_LT(r.certificate.bound,.5+1e-12);
}
TEST(ReoptimizedSupport, Exact100PivotBudget)
{
  n::Problem p;p.columns=1;
  for(int i=0;i<101;++i) {
    const double scale=std::ldexp(1.,2*(100-i));
    p.a.push_back(scale);p.b.push_back(scale*(1.-(i+1)/200.));
  }
  a::Session solver(p,{});const auto r=solver.support({1.});
  EXPECT_EQ(r.stop,a::Stop::kBudget);EXPECT_EQ(r.pivots,100);
  EXPECT_GE(r.certificate.bound,p.b.back()/p.a.back());EXPECT_LT(r.certificate.bound,.5+1e-12);
}
TEST(ReoptimizedSupport, EmptyIsNotAnInfeasibilityProof)
{
  a::Session solver(n::Problem{1,{1.,-1.},{-.5,-.5}},{});
  const auto r=solver.support({1.});EXPECT_EQ(r.stop,a::Stop::kNumerical);
  EXPECT_TRUE(std::isfinite(r.certificate.bound));EXPECT_LE(r.pivots,100);
  EXPECT_TRUE(r.backend_attempted);EXPECT_FALSE(r.backend.valid);
  EXPECT_FALSE(r.used_backend);EXPECT_DOUBLE_EQ(r.final_bound,r.certificate.bound);
}
TEST(ReoptimizedSupport, HoldsInputCopyAndWarmStaysFixedProblem)
{
  n::Problem p{1,{1.},{.2}};a::Session solver(p,{});p.b[0]=.9;
  auto r=solver.support({1.});EXPECT_LT(r.certificate.bound,.2+1e-12);
  r=solver.support({2.});EXPECT_EQ(r.initial,0);EXPECT_LT(r.certificate.bound,.4+1e-12);
}
TEST(ReoptimizedSupport, InvalidAndNonfinite)
{
  EXPECT_THROW((a::Session(n::Problem{0,{},{}},{})),std::invalid_argument);
  EXPECT_THROW((a::Session(n::Problem{1,{1.},{0.}},{{-1.}})),std::invalid_argument);
  a::Session solver(n::Problem{1,{1.},{0.}},{});
  EXPECT_THROW(solver.support({}),std::invalid_argument);
  EXPECT_THROW(solver.support({std::numeric_limits<double>::infinity()}),std::invalid_argument);
}
TEST(ReoptimizedSupport, TightensInitialAndAppendedRhsWithStableBoxRows)
{
  a::Session solver(n::Problem{2,{1.,0.,0.,1.},{.5,.75}},{});
  solver.support({1.,1.});solver.append({2,{1.,1.},{1.4}});
  const auto matrix=solver.problem().a;solver.tighten_bounds({0,2},{.25,.8});
  EXPECT_EQ(solver.problem().a,matrix);EXPECT_EQ(solver.problem().b,(std::vector<double>{.25,.75,.8}));
  const auto r=solver.support({1.,1.});EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
  EXPECT_GE(r.final_bound,.8);EXPECT_LT(r.final_bound,.8+1e-12);
  EXPECT_NEAR(solver.support({-1.,-1.}).final_bound,2.,1e-12);
}
TEST(ReoptimizedSupport, InvalidRhsBatchDoesNotPartiallyMutate)
{
  a::Session solver(n::Problem{2,{1.,0.,0.,1.},{.5,.75}},{});solver.support({1.,1.});
  const auto bounds=solver.problem().b;const auto rows=solver.warm_rows();
  EXPECT_THROW(solver.tighten_bounds({0},{.25,.5}),std::invalid_argument);
  EXPECT_THROW(solver.tighten_bounds({0,0},{.25,.2}),std::invalid_argument);
  EXPECT_THROW(solver.tighten_bounds({-1},{.2}),std::invalid_argument);
  EXPECT_THROW(solver.tighten_bounds({2},{.2}),std::invalid_argument);
  EXPECT_THROW(solver.tighten_bounds({0,1},{.25,.8}),std::invalid_argument);
  EXPECT_THROW(solver.tighten_bounds({0},{std::numeric_limits<double>::quiet_NaN()}),std::invalid_argument);
  EXPECT_THROW(solver.tighten_bounds({0},{-std::numeric_limits<double>::infinity()}),std::invalid_argument);
  EXPECT_EQ(solver.problem().b,bounds);EXPECT_EQ(solver.warm_rows(),rows);
  solver.tighten_bounds({},{});EXPECT_NEAR(solver.support({1.,1.}).final_bound,1.25,1e-12);
}

TEST(ReoptimizedSupport, DoesNotWalkEveryRedundantHistoryFace)
{
  n::Problem p;p.columns=1;
  for(int i=0;i<101;++i) {p.a.push_back(1.);p.b.push_back(1.-(i+1)/200.);}
  a::Session solver(p,{});const auto r=solver.support({1.});
  EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);EXPECT_EQ(r.pivots,1);
  EXPECT_LT(r.certificate.bound,.495+1e-12);
}

TEST(ReoptimizedSupport, CandidateRowsValidateAtomicallyAndRemainOnlyCandidates)
{
  a::Session solver(n::Problem{2,{1.,0.,0.,1.},{.5,.75}},{});
  ASSERT_TRUE(solver.use_basis_candidate({0,1}));const auto old=solver.warm_rows();
  EXPECT_FALSE(solver.use_basis_candidate({0}));EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_FALSE(solver.use_basis_candidate({0,0}));EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_FALSE(solver.use_basis_candidate({-1,1}));EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_FALSE(solver.use_basis_candidate({0,6}));EXPECT_EQ(solver.warm_rows(),old);
  solver.append({2,{1.,0.},{.25}});ASSERT_TRUE(solver.use_basis_candidate({6,1}));
  const auto cut=solver.support({1.,1.});EXPECT_EQ(cut.initial,0);EXPECT_NEAR(cut.final_bound,1.,1e-12);
  // 两个互异行也可能线性相关；support重新factor，失败时仍走原安全回退。
  ASSERT_TRUE(solver.use_basis_candidate({0,2}));
  EXPECT_NEAR(solver.support({1.,1.}).final_bound,1.,1e-12);
}

TEST(ReoptimizedSupport, PrimalCandidateValidatesBeforeChangingWarm)
{
  a::Session solver(n::Problem{2,{1.,0.,0.,1.},{.5,.75}},{});
  solver.support({1.,1.});const auto old=solver.warm_rows();
  EXPECT_THROW(solver.support_primal_candidate({1.},{0,1}),std::invalid_argument);
  EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_THROW(solver.support_primal_candidate({1.,1.},{0,0}),std::invalid_argument);
  EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_THROW(solver.support_primal_candidate({1.,1.},{-1,1}),std::invalid_argument);
  EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_THROW(solver.support_primal_candidate({1.,1.},{0,6}),std::invalid_argument);
  EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_THROW(solver.support_primal_candidate({1.,std::numeric_limits<double>::infinity()},old),std::invalid_argument);
  EXPECT_EQ(solver.warm_rows(),old);
  EXPECT_EQ(solver.support_primal_candidate({0.,0.},old).stop,a::Stop::kZero);
}

TEST(ReoptimizedSupport, InfeasibleAndSingularPrimalCandidatesUseOriginalRoute)
{
  a::Session solver(n::Problem{2,{1.,0.,0.,1.},{.5,.75}},{});
  solver.append({2,{1.,0.},{.25}});
  const auto cut=solver.support_primal_candidate({-1.,-1.},{0,1});
  EXPECT_NE(cut.initial,3);EXPECT_NEAR(cut.final_bound,2.,1e-12);
  const auto singular=solver.support_primal_candidate({1.,-1.},{0,2});
  EXPECT_NE(singular.initial,3);EXPECT_NEAR(singular.final_bound,1.25,1e-12);
  a::Session empty(n::Problem{1,{1.,-1.},{-.5,-.5}},{});
  const auto rejected=empty.support_primal_candidate({1.},{0});
  EXPECT_EQ(rejected.stop,a::Stop::kNumerical);EXPECT_TRUE(rejected.backend_attempted);
  EXPECT_FALSE(rejected.backend.valid);EXPECT_FALSE(rejected.used_backend);
  EXPECT_DOUBLE_EQ(rejected.final_bound,rejected.certificate.bound);
}

TEST(ReoptimizedSupport, PrimalAndDualDoNotReceiveSeparate100PivotBudgets)
{
  n::Problem p;p.columns=2;
  for(int k=0;k<204;++k) {
    const double angle=2.*std::acos(-1.)*k/204.;
    p.a.push_back(std::cos(angle));p.a.push_back(std::sin(angle));p.b.push_back(.8);
  }
  a::Session solver(p,{});solver.support({1.,.01});
  const auto r=solver.support_primal_candidate({-1.,-.01},solver.warm_rows());
  EXPECT_EQ(r.initial,3);EXPECT_EQ(r.stop,a::Stop::kBudget);EXPECT_EQ(r.pivots,100);
  EXPECT_TRUE(r.backend_attempted);EXPECT_TRUE(r.backend.valid);
  EXPECT_TRUE(std::isfinite(r.final_bound));
}

TEST(ReoptimizedSupport, PrimalPivotSkipsDuplicateNormalWithRoundedPositiveSlope)
{
  // 同A冗余面必须保持在基外；其理论零斜率可能被浮点点积算成小正数。
  n::Problem p{7,{
    0.0,0.0,0.7250000000000015,0.0,-1.0,0.0,0.6621529753410297,
    0.0,0.0,0.0,-0.7250000000000015,0.0,-1.0,-0.1955026640006785,
    0.005261769449905766,1.0500000000000682,0.016753605259137334,-0.0004012060792814409,0.0004779671010635134,-2.2905319690228315e-05,0.0,
    0.005261769449905766,12.899999999999864,0.19423473798979107,-0.05884219646721259,0.004890541231214737,-0.003262536614672238,0.0,
    0.005261769449905766,15.0,0.22118664839788824,-0.07875017682861249,0.005297848108816162,-0.004320051726521255,0.0,
    -0.005261769449905766,-3.8999999999998636,-0.06192376636655409,0.005521485199758135,-0.0017493049579699169,0.0003144566260801465,-0.0,
    0.0,0.0,-0.7250000000000015,0.0,-1.0,0.0,-0.7250000000000015,
    0.0,0.0,-0.7250000000000015,0.0,-1.0,0.0,-0.7250000000000015
  },{0.66215297534103,0.1955026640006786,-0.0017634657497289494,-0.0017637829085834593,-0.001594437937365008,0.002069749116821403,0.7250000000000015,0.7250000000000019}};
  a::Session solver(p,{});
  const auto r=solver.support_primal_candidate({0.005261769449905766,20.129999999999768,0.2780440328879061,-0.13741703789948495,0.005571998733181404,-0.007287794768272767,0.0},{0,1,2,3,4,5,6});
  EXPECT_EQ(r.initial,3);EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
  EXPECT_FALSE(r.backend_attempted);EXPECT_LE(r.max_violation,1e-9);
  EXPECT_TRUE(std::isfinite(r.final_bound));

  // 同法向但更强的面不能按冗余面忽略；保留原数值退出和后端处理。
  p.b.back()=std::nextafter(p.b[6],-std::numeric_limits<double>::infinity());
  a::Session stronger(p,{});
  const auto s=stronger.support_primal_candidate({0.005261769449905766,20.129999999999768,0.2780440328879061,-0.13741703789948495,0.005571998733181404,-0.007287794768272767,0.0},{0,1,2,3,4,5,6});
  EXPECT_EQ(s.stop,a::Stop::kNumerical);EXPECT_TRUE(s.backend_attempted);
}

TEST(ReoptimizedSupport, PrimalPivotSkipsExactlyImpliedMidpointNormal)
{
  // 第148帧第3次换基的7条实际基行与候选；末行由第5、6行平均严格蕴含。
  n::Problem p{7,{
    0.005261769449905766,21.449999999999932,0.2450873609735062,-0.10013566582834935,0.006978632770809751,-0.006845213402189703,0.,
    0.,0.,0.,-0.7250000000000015,0.,-1.,-0.19380664672431697,
    0.005261769449905766,12.899999999999864,0.15742743935450598,-0.03740345277293388,0.005250645129204571,-0.0026442890204076896,0.,
    0.005261769449905766,21.,0.24098868905882942,-0.0961802770750333,0.006940383048729558,-0.0065895344664523665,0.,
    0.005261769449905766,1.0500000000000682,0.013287577506369276,-0.000252319115605476,0.00047817065745916413,-1.8166609871990425e-05,0.,
    0.,0.,-0.7250000000000015,0.,-1.,0.,-0.7250000000000015,
    0.,0.,0.7250000000000015,0.,-1.,0.,0.7250000000000015,
    0.,0.,0.,0.,-1.,0.,0.
  },{-0.0014523919202101985,0.19380664672431705,-0.0017637829085836363,
    -0.0014533387349653915,-0.0017634657497289563,0.7250000000000015,
    0.7250000000000015,0.7250000000000021}};
  const std::vector<double> q{0.005261769449905766,22.199999999999932,
    0.25177370462466003,-0.10687451458233654,0.007027846062854311,-0.007277833649306556,0.};
  const std::vector<int> basis{0,1,2,3,4,5,6};
  a::Session solver(p,{});const auto r=solver.support_primal_candidate(q,basis);
  EXPECT_EQ(r.initial,3);EXPECT_EQ(r.stop,a::Stop::kNumericOptimum);
  EXPECT_FALSE(r.backend_attempted);EXPECT_LE(r.max_violation,1e-9);
  EXPECT_TRUE(std::isfinite(r.final_bound));

  // 更强的平均面与只有一ulp差别的法向都不得被“近似冗余”过滤。
  auto stronger=p;stronger.b.back()=std::nextafter(p.b[5],-std::numeric_limits<double>::infinity());
  a::Session strong(stronger,{});const auto s=strong.support_primal_candidate(q,basis);
  EXPECT_EQ(s.stop,a::Stop::kNumerical);EXPECT_TRUE(s.backend_attempted);
  auto nearby=p;nearby.a[7*7+4]=std::nextafter(-1.,-std::numeric_limits<double>::infinity());
  a::Session near(nearby,{});const auto t=near.support_primal_candidate(q,basis);
  EXPECT_EQ(t.stop,a::Stop::kNumerical);EXPECT_TRUE(t.backend_attempted);
}
