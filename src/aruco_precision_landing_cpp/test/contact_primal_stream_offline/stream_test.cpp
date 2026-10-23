// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 同一翻译单元直接核纯守门函数，不增加正式接口或后端注入配置。
#include "stream.cpp"
#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp::primal_stream_offline
{
namespace
{
n::Problem polygon()
{return {2,{1.,0.,-1.,0.,0.,1.,0.,-1.,1.,1.},{.5,.5,.4,.4,.6}};}
n::Result backend_result()
{
  n::Result raw;raw.valid=true;raw.status=0;raw.iterations=1;
  raw.primal={.3,.3};raw.dual={0.,0.,0.,0.,1.};
  // 独立区间认证不能消费原native的bound。
  raw.certified_bound=-1e100;return raw;
}

TEST(PrimalStream,FreshFactorAndOutwardResidual)
{
  const auto checked=fresh_basis(polygon(),{1.,1.},{0,4});
  ASSERT_TRUE(checked.valid);ASSERT_TRUE(checked.feasible);
  ASSERT_EQ(checked.lambda.size(),2u);EXPECT_DOUBLE_EQ(checked.lambda[0],0.);
  EXPECT_DOUBLE_EQ(checked.lambda[1],1.);EXPECT_GE(checked.bound,.6);
  EXPECT_LT(checked.bound,.6+1e-12);
  const n::Problem scalar{1,{3.},{1.}};
  const double upper=certificate(scalar,{1.},{0},{1./3.});
  EXPECT_GE(upper,1./3.);EXPECT_LT(upper,1./3.+1e-12);
}

TEST(PrimalStream,RejectsEveryNegativeRawLambda)
{
  for(double negative:{-5e-10,-1e-12}) {
    const auto checked=fresh_basis(polygon(),{1.+negative,1.},{0,4});
    EXPECT_TRUE(checked.feasible);EXPECT_FALSE(checked.valid);
    EXPECT_EQ(checked.reason,"NEGATIVE_FINAL_RAW");
    ASSERT_EQ(checked.lambda.size(),2u);EXPECT_LT(checked.lambda[0],0.);
  }
  EXPECT_THROW(certificate(polygon(),{1.,1.},{0,4},{-1e-300,1.}),std::runtime_error);
}

TEST(PrimalStream,BadBasisAndFullRowsAreRejected)
{
  const auto p=polygon();
  for(const auto & rows:std::vector<std::vector<int>>{{},{0},{0,0},{-1,4},{0,5}}) {
    const auto checked=fresh_basis(p,{1.,1.},rows);
    EXPECT_FALSE(checked.valid);EXPECT_EQ(checked.reason,"BASIS_ROWS");
  }
  EXPECT_EQ(fresh_basis(p,{1.,1.},{0,1}).reason,"BASIS_RANK");
  const auto outside=fresh_basis(p,{1.,1.},{0,2});
  EXPECT_FALSE(outside.feasible);EXPECT_FALSE(outside.valid);
  EXPECT_EQ(outside.reason,"BASIS_FULL_PRIMAL");
  EXPECT_FALSE(numeric_feasible(p,{1.000000002,0.}));
  EXPECT_FALSE(numeric_feasible(p,{.5,.4}));
  EXPECT_FALSE(numeric_feasible(p,{0.}));
  EXPECT_FALSE(numeric_feasible(p,{std::numeric_limits<double>::quiet_NaN(),0.}));
}

TEST(PrimalStream,NumericToleranceDoesNotProveExactFeasibility)
{
  const n::Problem p{1,{1.},{0.}};
  EXPECT_TRUE(numeric_feasible(p,{5e-10}));
  EXPECT_FALSE(numeric_feasible(p,{2e-9}));
  EXPECT_FALSE(numeric_feasible({1,{std::numeric_limits<double>::max()},{0.}},{2.}));
}

TEST(PrimalStream,BackendIsRecheckedWithoutNativeBound)
{
  const auto checked=strict_backend(polygon(),{1.,1.},backend_result());
  EXPECT_TRUE(checked.valid);EXPECT_GE(checked.bound,.6);
  EXPECT_LT(checked.bound,.6+1e-12);
  EXPECT_EQ(checked.rows,(std::vector<int>{0,1,2,3,4}));
  auto raw=backend_result();raw.dual[0]=-1e-300;
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_RAW_DUAL");
  raw=backend_result();raw.dual[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(strict_backend(polygon(),{1.,1.},raw).reason,"BACKEND_RAW_DUAL");
  raw=backend_result();raw.dual.pop_back();
  EXPECT_FALSE(strict_backend(polygon(),{1.,1.},raw).valid);
}

TEST(PrimalStream,BackendStatusAndAllPrimalConstraintsAreRequired)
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

TEST(PrimalStream,ExistingBackendConsumesTheOnlyFallback)
{
  SupportResult out;out.discovery.backend_attempted=true;
  out.discovery.backend=backend_result();out.discovery.backend.status=2;
  int calls=0;
  const auto solver=[&](const n::Problem &,const std::vector<double> &) {++calls;return backend_result();};
  const auto & first=backend_once(polygon(),{1.,1.},out,solver);
  EXPECT_EQ(&first,&out.discovery.backend);EXPECT_EQ(first.status,2);
  backend_once(polygon(),{1.,1.},out,solver);
  EXPECT_EQ(calls,0);EXPECT_FALSE(out.guard_backend_attempted);
}

TEST(PrimalStream,GuardBackendIsExecutedOnlyOnceAndRetainsFailure)
{
  SupportResult out;int calls=0;
  const auto solver=[&](const n::Problem &,const std::vector<double> &) {
      ++calls;auto raw=backend_result();raw.dual[0]=-1e-300;return raw;
    };
  const auto & first=backend_once(polygon(),{1.,1.},out,solver);
  EXPECT_EQ(&first,&out.guard_backend);EXPECT_TRUE(out.guard_backend_attempted);
  EXPECT_LT(first.dual[0],0.);
  backend_once(polygon(),{1.,1.},out,solver);EXPECT_EQ(calls,1);
  EXPECT_FALSE(strict_backend(polygon(),{1.,1.},first).valid);
}

TEST(PrimalStream,ZeroDirectionDoesNotSolveOrInventAPoint)
{
  Stream stream(polygon());const auto out=stream.support({0.,-0.});
  EXPECT_TRUE(out.valid);EXPECT_DOUBLE_EQ(out.bound,0.);
  EXPECT_EQ(out.reason,"ZERO_DIRECTION");EXPECT_TRUE(out.rows.empty());
  EXPECT_TRUE(out.primal.empty());EXPECT_TRUE(out.raw_lambda.empty());
  EXPECT_FALSE(out.discovery.backend_attempted);EXPECT_FALSE(out.guard_backend_attempted);
  EXPECT_GE(out.total_s,0.);
}

TEST(PrimalStream,OwnedProblemAndFixedVersionImplicitBox)
{
  n::Problem p{2,{}, {}};Stream stream(p);p.columns=1;p.a={1.};p.b={-100.};
  for(const auto & q:std::vector<std::vector<double>>{{1.,2.},{-2.,-1.},{1.,-1.}}) {
    const auto out=stream.support(q);ASSERT_TRUE(out.valid);
    EXPECT_FALSE(out.selected_backend);EXPECT_FALSE(out.discovery.backend_attempted);
    EXPECT_FALSE(out.guard_backend_attempted);ASSERT_EQ(out.rows.size(),2u);
    EXPECT_EQ(out.raw_rows,out.rows);EXPECT_EQ(out.raw_lambda,out.weights);
    EXPECT_GE(out.bound,std::abs(q[0])+std::abs(q[1]));
    EXPECT_LT(out.bound,std::abs(q[0])+std::abs(q[1])+1e-12);
    for(int row:out.rows) {EXPECT_GE(row,0);EXPECT_LT(row,4);}
  }
}

TEST(PrimalStream,JointAndControlUseTheSameStrictFinalGuard)
{
  Stream joint(polygon(),true),control(polygon(),false);
  for(const auto & q:std::vector<std::vector<double>>{{1.,1.},{-1.,1.},{-1.,-1.},{1.,-1.}}) {
    const auto a=joint.support(q),b=control.support(q);
    ASSERT_TRUE(a.valid);ASSERT_TRUE(b.valid);
    EXPECT_NEAR(a.bound,b.bound,1e-12);
    EXPECT_TRUE(std::all_of(a.weights.begin(),a.weights.end(),[](double v) {return v>=0.;}));
    EXPECT_TRUE(std::all_of(b.weights.begin(),b.weights.end(),[](double v) {return v>=0.;}));
    EXPECT_TRUE(numeric_feasible(polygon(),a.primal));
    EXPECT_TRUE(numeric_feasible(polygon(),b.primal));
    EXPECT_FALSE(a.discovery.backend_attempted && a.guard_backend_attempted);
    EXPECT_FALSE(b.discovery.backend_attempted && b.guard_backend_attempted);
  }
}

TEST(PrimalStream,MicroNegativeTerminalBasisUsesOneActualGuardBackend)
{
  Stream stream({1,{1.},{0.}});
  ASSERT_TRUE(stream.support({1.}).valid);
  const auto out=stream.support({-5e-10});
  EXPECT_FALSE(out.discovery.backend_attempted);EXPECT_TRUE(out.guard_backend_attempted);
  ASSERT_EQ(out.raw_rows,(std::vector<int>{0}));ASSERT_EQ(out.raw_lambda.size(),1u);
  EXPECT_DOUBLE_EQ(out.raw_lambda[0],-5e-10);
  EXPECT_EQ(out.reason.find("NEGATIVE_FINAL_RAW:"),0u);
  EXPECT_EQ(out.guard_backend.dual.size(),1u);
  ASSERT_TRUE(out.valid);EXPECT_TRUE(out.selected_backend);EXPECT_GE(out.weights[0],0.);
  EXPECT_EQ(out.raw_primal,(std::vector<double>{0.}));
  EXPECT_EQ(out.primal,out.guard_backend.primal);
}

TEST(PrimalStream,FailedDiscoveryBackendIsNotExecutedAgain)
{
  Stream stream({1,{1.,-1.},{0.,-.1}});
  const auto out=stream.support({1.});
  EXPECT_TRUE(out.discovery.backend_attempted);EXPECT_FALSE(out.guard_backend_attempted);
  EXPECT_FALSE(out.valid);EXPECT_FALSE(out.selected_backend);
  EXPECT_EQ(out.discovery.backend.dual.size(),2u);
  EXPECT_EQ(out.guard_backend.status,-1);
}

TEST(PrimalStream,InvalidInputAndNonfiniteArithmeticFail)
{
  EXPECT_THROW(Stream(n::Problem{}),std::invalid_argument);
  EXPECT_THROW(Stream((n::Problem{1,{1.},{std::numeric_limits<double>::infinity()}})),std::invalid_argument);
  Stream stream(polygon());EXPECT_THROW(stream.support({1.}),std::invalid_argument);
  EXPECT_THROW(stream.support({std::numeric_limits<double>::quiet_NaN(),1.}),std::invalid_argument);
  EXPECT_THROW(stream.support({1.,std::numeric_limits<double>::infinity()}),std::invalid_argument);
  const auto bad=fresh_basis(polygon(),{std::numeric_limits<double>::infinity(),1.},{0,4});
  EXPECT_FALSE(bad.valid);EXPECT_EQ(bad.reason,"BASIS_NONFINITE");
  EXPECT_THROW(certificate({1,{std::numeric_limits<double>::max()},{1.}},
    {1.},{0},{std::numeric_limits<double>::max()}),std::runtime_error);
}
}
}
