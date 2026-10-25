// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "publication.hpp"
#include <gtest/gtest.h>
#include <xmmintrin.h>
namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
namespace
{
std::vector<g::Leaf> leaves()
{std::vector<g::Leaf> out;for(int axis=0;axis<6;++axis) {g::Leaf l;l.id=axis;l.axis=axis;for(auto & side:l.upper) {side={.001,.001};}out.push_back(l);}return out;}
}
TEST(GlobalPhysical,RestrictedStationaryPointAndLinearCellEndpoints)
{
  EXPECT_GE(g::restricted(0.,0.,2.,g::I(0.,.16)),.0064);EXPECT_LT(g::restricted(0.,0.,2.,g::I(0.,.04)),.005);
  EXPECT_NEAR(g::restricted(1.,3.,0.,g::I(.04,.08)),2.,1e-13);EXPECT_GE(g::restricted(-1.,2.,0.,g::I(.16)),2.);
}
TEST(GlobalPhysical,SecantContainsConstantAccelerationAllOriginalCells)
{
  for(double M:{0.,.125,2.}) {for(double acceleration:{-M,M}) {const auto f=[&](double t){return .01+.1*t+acceleration*t*t/2.;};
    for(int k=0;k<32;++k) {const double a=k/200.,b=(k+1)/200.;const auto v=g::secant(g::I(f(0.)),g::I(f(.16)),M,g::I(a,b));for(double t:{a,b,(a+b)/2.}) {EXPECT_LE(v.lo,.1+acceleration*t+1e-14);EXPECT_GE(v.hi,.1+acceleration*t-1e-14);}}}}
}
TEST(GlobalPhysical,FreshFull200CellsAndConditionalUnion)
{
  auto data=leaves();const auto out=g::envelope(data,g::Mean{},1009.65);EXPECT_EQ(out["cells"].size(),200U);EXPECT_GE(out["longest_ideal_run_s"].get<double>(),.16);EXPECT_EQ(out["H_s"],0);EXPECT_TRUE(out["not_reachable_window"].get<bool>());
  auto another=data[0];another.id=99;for(auto & side:another.upper) {side={.002,.003};}data.push_back(another);const auto broad=g::envelope(data,g::Mean{},1009.65);EXPECT_LE(broad["cells"][0]["axis_error"][0][0][0].get<double>(),-.002);EXPECT_GE(broad["cells"][0]["axis_error"][0][0][1].get<double>(),.003);
  EXPECT_GT(out["cells"][32]["axis_error"][0][0][1].get<double>(),.001);
}
TEST(GlobalPhysical,MissingDuplicateInvalidBoundsNonfiniteAndTaskClockFailClosed)
{
  auto data=leaves();data.pop_back();
  EXPECT_ANY_THROW(g::envelope(data,g::Mean{},1009.65));
  data=leaves();data.push_back(data[0]);
  EXPECT_ANY_THROW(g::envelope(data,g::Mean{},1009.65));
  data=leaves();data[0].upper[0]={-2.,-2.};
  EXPECT_ANY_THROW(g::envelope(data,g::Mean{},1009.65));
  EXPECT_ANY_THROW(g::restricted(0.,0.,-1.,g::I(0.)));
  EXPECT_ANY_THROW(g::restricted(INFINITY,0.,1.,g::I(0.)));
  EXPECT_ANY_THROW(g::secant(g::I(),g::I(),1.,g::I(0.,1.)));
  EXPECT_EQ(g::envelope(leaves(),g::Mean{},1031.)["ideal_inside_cells"],0);
}
TEST(GlobalPhysical,FloatingPointEnvironmentCannotCreateCertifiedOutput)
{
  const auto csr=_mm_getcsr();_mm_setcsr(csr|0x8040);
  EXPECT_ANY_THROW(g::restricted(0.,0.,1.,g::I(0.,.16)));_mm_setcsr(csr);
}
