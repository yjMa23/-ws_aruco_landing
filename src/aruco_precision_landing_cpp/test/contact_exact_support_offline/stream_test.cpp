// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 只给此测试TU可见匿名守门函数，不增加正式DTO或可配置求解策略。
#include "stream.cpp"
#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp::exact_support_offline
{
namespace
{
n::Problem polygon()
{return {2,{1.,0.,-1.,0.,0.,1.,0.,-1.,1.,1.},{.5,.5,.4,.4,.6}};}
n::Result backend_result()
{
  n::Result raw;raw.valid=true;raw.status=0;raw.iterations=1;
  raw.primal={.3,.3};raw.dual={0.,0.,0.,0.,1.};raw.certified_bound=-1e100;return raw;
}

TEST(ExactStream,FreshRawNegativeDoesNotGateExactConstruction)
{
  NumericBasis basis;basis.rows={0,4};basis.point={.5,.1};basis.lambda={-1e-19,1.};basis.feasible=true;
  SupportResult out;out.discovery.stop=r::Stop::kNumericOptimum;
  out.raw_rows=basis.rows;out.raw_lambda=basis.lambda;out.raw_primal=basis.point;
  ASSERT_TRUE(construct_if_eligible(polygon(),{1.,1.},basis,out));
  EXPECT_TRUE(out.exact.attempted);EXPECT_TRUE(out.exact.valid);
  EXPECT_EQ(out.exact.lambda_exact,(std::vector<std::string>{"0","1"}));
  EXPECT_EQ(out.exact.weights,(std::vector<double>{0.,1.}));
  EXPECT_EQ(out.raw_lambda,basis.lambda);EXPECT_LT(out.raw_lambda[0],0.);
  EXPECT_EQ(out.raw_primal,basis.point);EXPECT_EQ(out.raw_rows,basis.rows);
}

TEST(ExactStream,NumericOptimumAndCompleteNumericPointAreRequired)
{
  const auto basis=fresh_numeric(polygon(),{1.,1.},{0,4});ASSERT_TRUE(basis.feasible);
  for(auto stop:{r::Stop::kBudget,r::Stop::kCycle,r::Stop::kNumerical,r::Stop::kZero}) {
    SupportResult out;out.discovery.stop=stop;
    EXPECT_FALSE(construct_if_eligible(polygon(),{1.,1.},basis,out));
    EXPECT_FALSE(out.exact.attempted);EXPECT_TRUE(out.exact.rows.empty());
  }
  auto outside=basis;outside.feasible=false;
  SupportResult out;out.discovery.stop=r::Stop::kNumericOptimum;
  EXPECT_FALSE(construct_if_eligible(polygon(),{1.,1.},outside,out));
  EXPECT_FALSE(out.exact.attempted);
}

TEST(ExactStream,FailedExactNegativeIsPreserved)
{
  const auto basis=fresh_numeric(polygon(),{1.-5e-10,1.},{0,4});ASSERT_TRUE(basis.feasible);
  ASSERT_LT(basis.lambda[0],0.);
  SupportResult out;out.discovery.stop=r::Stop::kNumericOptimum;
  EXPECT_FALSE(construct_if_eligible(polygon(),{1.-5e-10,1.},basis,out));
  EXPECT_TRUE(out.exact.attempted);EXPECT_FALSE(out.exact.valid);
  EXPECT_EQ(out.exact.rows,basis.rows);ASSERT_FALSE(out.exact.lambda_exact.empty());
  EXPECT_EQ(out.exact.lambda_exact[0].front(),'-');
}

TEST(ExactStream,FreshBasisRejectsBadRowsRankAndFullPrimal)
{
  const auto problem=polygon();
  for(const auto & rows:std::vector<std::vector<int>>{{},{0},{0,0},{-1,4},{0,5}}) {
    const auto checked=fresh_numeric(problem,{1.,1.},rows);
    EXPECT_FALSE(checked.feasible);EXPECT_EQ(checked.reason,"BASIS_ROWS");
  }
  EXPECT_EQ(fresh_numeric(problem,{1.,1.},{0,1}).reason,"BASIS_RANK");
  const auto outside=fresh_numeric(problem,{1.,1.},{0,2});
  EXPECT_FALSE(outside.feasible);EXPECT_EQ(outside.reason,"BASIS_FULL_PRIMAL");
  EXPECT_EQ(outside.point,(std::vector<double>{.5,.4}));
}

TEST(ExactStream,FullNumericAndFinitePointAreQualityGates)
{
  EXPECT_FALSE(numeric_feasible(polygon(),{.5,.4}));
  EXPECT_FALSE(numeric_feasible(polygon(),{1.1,0.}));
  EXPECT_FALSE(numeric_feasible(polygon(),{0.}));
  EXPECT_FALSE(numeric_feasible(polygon(),{0.,std::numeric_limits<double>::quiet_NaN()}));
  EXPECT_FALSE(numeric_feasible({2,{std::numeric_limits<double>::max(),std::numeric_limits<double>::max()},{0.}}, {.75,.75}));
  EXPECT_TRUE(numeric_feasible({2,{1.,0.},{0.}},{5e-10,0.}));
  EXPECT_FALSE(numeric_feasible({2,{1.,0.},{0.}},{2e-9,0.}));
}

TEST(ExactStream,BackendUsesItsOwnStrictRawAndIndependentIntervalBound)
{
  const auto checked=strict_backend(polygon(),{1.,1.},backend_result());
  EXPECT_TRUE(checked.valid);EXPECT_GE(checked.bound,.6);EXPECT_LT(checked.bound,.6+1e-12);
  auto raw=backend_result();raw.dual[0]=-1e-300;
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_RAW_DUAL");
  raw=backend_result();raw.dual[0]=std::numeric_limits<double>::infinity();
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_RAW_DUAL");
  raw=backend_result();raw.dual.pop_back();
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_RAW_DUAL");
}

TEST(ExactStream,BackendStatusIterationAndFullPointAreRequired)
{
  auto raw=backend_result();raw.valid=false;
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_STATUS");
  raw=backend_result();raw.status=1;
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_STATUS");
  for(int iterations:{-1,101}) {
    raw=backend_result();raw.iterations=iterations;
    EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_STATUS");
  }
  for(const auto & point:std::vector<std::vector<double>>{{.5,.4},{1.1,0.},{0.},
      {0.,std::numeric_limits<double>::infinity()}}) {
    raw=backend_result();raw.primal=point;
    EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_FULL_PRIMAL");
  }
}

TEST(ExactStream,SessionBackendAlreadyConsumesTheOnlyAttempt)
{
  SupportResult out;out.discovery.backend_attempted=true;
  out.discovery.backend=backend_result();out.discovery.backend.status=2;
  int calls=0;
  const auto solver=[&](const n::Problem &,const std::vector<double> &) {++calls;return backend_result();};
  const auto & actual=backend_once(polygon(),{1.,1.},out,solver);
  EXPECT_EQ(&actual,&out.discovery.backend);EXPECT_EQ(actual.status,2);
  backend_once(polygon(),{1.,1.},out,solver);
  EXPECT_EQ(calls,0);EXPECT_FALSE(out.guard_backend_attempted);
}

TEST(ExactStream,GuardFailureIsKeptWithoutSecondBackend)
{
  SupportResult out;int calls=0;
  const auto solver=[&](const n::Problem &,const std::vector<double> &) {
      ++calls;auto raw=backend_result();raw.dual[0]=-1e-300;return raw;
    };
  const auto & actual=backend_once(polygon(),{1.,1.},out,solver);
  EXPECT_EQ(&actual,&out.guard_backend);EXPECT_LT(actual.dual[0],0.);
  backend_once(polygon(),{1.,1.},out,solver);EXPECT_EQ(calls,1);
  EXPECT_FALSE(strict_backend(polygon(),{1.,1.},actual).valid);
}

TEST(ExactStream,ZeroDirectionRunsNeitherConstructNorBackend)
{
  Stream stream(polygon());const auto out=stream.support({0.,-0.});
  EXPECT_TRUE(out.valid);EXPECT_DOUBLE_EQ(out.bound,0.);EXPECT_EQ(out.reason,"ZERO_DIRECTION");
  EXPECT_TRUE(out.primal.empty());EXPECT_TRUE(out.raw_primal.empty());
  EXPECT_TRUE(out.raw_rows.empty());EXPECT_TRUE(out.raw_lambda.empty());
  EXPECT_FALSE(out.exact.attempted);EXPECT_FALSE(out.exact.valid);EXPECT_TRUE(out.exact.rows.empty());
  EXPECT_FALSE(out.discovery.backend_attempted);EXPECT_FALSE(out.guard_backend_attempted);
}

TEST(ExactStream,ImmutableOwnedProblemAndImplicitBoxIDs)
{
  n::Problem problem{2,{}, {}};Stream stream(problem);problem.b={-100.};problem.a={1.,0.};
  for(const auto & q:std::vector<std::vector<double>>{{1.,2.},{-2.,-1.},{1.,-1.}}) {
    const auto out=stream.support(q);ASSERT_TRUE(out.valid);ASSERT_TRUE(out.exact.valid);
    EXPECT_FALSE(out.selected_backend);EXPECT_FALSE(out.discovery.backend_attempted);
    EXPECT_FALSE(out.guard_backend_attempted);EXPECT_EQ(out.rows,out.raw_rows);
    EXPECT_EQ(out.rows,out.exact.rows);EXPECT_EQ(out.weights,out.exact.weights);
    EXPECT_EQ(out.primal,out.raw_primal);EXPECT_GE(out.bound,std::abs(q[0])+std::abs(q[1]));
    EXPECT_LT(out.bound,std::abs(q[0])+std::abs(q[1])+1e-12);
    for(int row:out.rows) {EXPECT_GE(row,0);EXPECT_LT(row,4);}
  }
}

TEST(ExactStream,JointAndControlHaveTheSameExactProofContract)
{
  Stream joint(polygon(),true),control(polygon(),false);
  for(const auto & q:std::vector<std::vector<double>>{{1.,1.},{-1.,1.},{-1.,-1.},{1.,-1.}}) {
    const auto a=joint.support(q),b=control.support(q);
    ASSERT_TRUE(a.valid);ASSERT_TRUE(b.valid);ASSERT_TRUE(a.exact.valid);ASSERT_TRUE(b.exact.valid);
    EXPECT_NEAR(a.bound,b.bound,1e-12);EXPECT_EQ(a.weights,a.exact.weights);
    EXPECT_EQ(b.weights,b.exact.weights);EXPECT_EQ(a.primal,a.raw_primal);
    EXPECT_EQ(b.primal,b.raw_primal);EXPECT_TRUE(numeric_feasible(polygon(),a.primal));
    EXPECT_TRUE(numeric_feasible(polygon(),b.primal));
  }
}

TEST(ExactStream,ActualExactNegativeFallbackKeepsBothProofsAndPoints)
{
  Stream stream({2,{1.,0.,0.,1.},{0.,.5}});
  ASSERT_TRUE(stream.support({1.,1.}).exact.valid);
  const auto out=stream.support({-5e-10,1.});
  ASSERT_TRUE(out.exact.attempted);EXPECT_FALSE(out.exact.valid);
  ASSERT_FALSE(out.exact.lambda_exact.empty());EXPECT_EQ(out.exact.lambda_exact[0].front(),'-');
  EXPECT_TRUE(out.guard_backend_attempted);EXPECT_FALSE(out.discovery.backend_attempted);
  ASSERT_TRUE(out.valid);EXPECT_TRUE(out.selected_backend);
  EXPECT_EQ(out.primal,out.guard_backend.primal);EXPECT_EQ(out.weights,out.guard_backend.dual);
  EXPECT_EQ(out.raw_primal,(std::vector<double>{0.,.5}));
  EXPECT_EQ(out.raw_rows,out.exact.rows);ASSERT_EQ(out.raw_lambda.size(),2u);
  EXPECT_LT(out.raw_lambda[0],0.);
}

TEST(ExactStream,ActualFailedSessionBackendIsNotRepeated)
{
  Stream stream({2,{1.,0.,-1.,0.},{0.,-.1}});
  const auto out=stream.support({1.,0.});
  EXPECT_TRUE(out.discovery.backend_attempted);EXPECT_FALSE(out.guard_backend_attempted);
  EXPECT_FALSE(out.valid);EXPECT_FALSE(out.selected_backend);EXPECT_FALSE(out.exact.attempted);
  EXPECT_EQ(out.discovery.backend.dual.size(),2u);EXPECT_EQ(out.guard_backend.status,-1);
}

TEST(ExactStream,InvalidInputAndDirectionsAreRejected)
{
  EXPECT_THROW(Stream(n::Problem{}),std::invalid_argument);
  EXPECT_THROW(Stream((n::Problem{1,{1.},{0.}})),std::invalid_argument);
  EXPECT_THROW(Stream((n::Problem{2,{1.,0.},{std::numeric_limits<double>::infinity()}})),std::invalid_argument);
  Stream stream(polygon());EXPECT_THROW(stream.support({1.}),std::invalid_argument);
  EXPECT_THROW(stream.support({std::numeric_limits<double>::quiet_NaN(),1.}),std::invalid_argument);
  EXPECT_THROW(stream.support({1.,std::numeric_limits<double>::infinity()}),std::invalid_argument);
}
}
}
