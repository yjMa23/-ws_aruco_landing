// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 独立测试目标直接编译实现，以核验内部证书原语而不新增生产公开接口。
#include "witness.cpp"
#include <gtest/gtest.h>
#include <limits>
namespace q=aruco_precision_landing_cpp::square_root_joint_support_offline;
namespace
{
TEST(WitnessResidual,SubnormalProductsRemainOutward)
{
  const double tiny=std::numeric_limits<double>::denorm_min();
  const q::Problem p{2,{tiny,0.},{0.}};
  const auto positive=q::row_residual(p,0,{.5,0.}),negative=q::row_residual(p,0,{-.5,-0.});
  // 精确乘积为±2^-1075，不能用舍入得到的零冒充精确值。
  EXPECT_LE(positive.lo,0.);EXPECT_GE(positive.hi,tiny);
  EXPECT_LE(negative.lo,-tiny);EXPECT_GE(negative.hi,0.);
}
TEST(WitnessResidual,SignedZeroAndCancellationContainExactResidual)
{
  const q::Problem zero{2,{0.,-0.},{-0.}},cancel{2,{3.,-5.},{-.125}};
  const auto a=q::row_residual(zero,0,{-0.,0.}),b=q::row_residual(cancel,0,{.25,.125});
  EXPECT_LE(a.lo,0.);EXPECT_GE(a.hi,0.);
  EXPECT_LE(b.lo,.25);EXPECT_GE(b.hi,.25);
}
TEST(WitnessResidual,NonfiniteFusedResultOrNeighborRetainsFiniteOriginalProof)
{
  const double maximum=std::numeric_limits<double>::max();
  for(double scale:{.75,.5}) {
    const double a=scale*maximum;const q::Problem p{2,{a,a},{-a}};
    const auto result=q::row_residual(p,0,{1.,-1.});
    // 新分支首步分别溢出或恰到DBL_MAX后邻居溢出；原残差精确等于a。
    EXPECT_TRUE(std::isfinite(result.lo));EXPECT_TRUE(std::isfinite(result.hi));
    EXPECT_LE(result.lo,a);EXPECT_GE(result.hi,a);
  }
}
TEST(WitnessResidual,OriginalOverflowStillRejects)
{
  const double maximum=std::numeric_limits<double>::max(),large=.75*maximum;
  const q::Problem product{2,{maximum,0.},{0.}},sum{2,{large,large},{0.}},subtract{2,{large,0.},{-large}};
  EXPECT_THROW(q::row_residual(product,0,{1.,0.}),std::runtime_error);
  EXPECT_THROW(q::row_residual(sum,0,{1.,1.}),std::runtime_error);
  EXPECT_THROW(q::row_residual(subtract,0,{1.,0.}),std::runtime_error);
}
}
