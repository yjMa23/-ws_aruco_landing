// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "chord.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <xmmintrin.h>
using namespace aruco_precision_landing_cpp;
namespace c=continuous_row_chord_offline;
TEST(RowChord,AffineDirectionsKeepSameCoordinates)
{
  c::Specification s;s.scale={2.,3.};auto q=c::analytic(s,c::I(1.,2.),0);EXPECT_LE(q[0].lo,2.);EXPECT_GE(q[0].hi,2.);EXPECT_LE(q[1].lo,3.);EXPECT_GE(q[1].hi,6.);
  q=c::analytic(s,c::I(1.,2.),2);for(auto x:q) {EXPECT_LE(x.lo,0.);EXPECT_GE(x.hi,0.);}
}
TEST(RowChord,HarmonicMatchesOriginalPointBasisAndPadding)
{
  c::Specification s;s.harmonic=true;s.scale={.1,8.,1.,1.,.01,.01,.02};s.frequency=.7;s.radius=.02;s.amplitude=.5;
  const auto q=c::analytic(s,c::I(9.8),0);const auto original=incremental_halfspace_offline::basis_direction(s,c::I(9.8),0);
  for(std::size_t j=0;j<q.size();++j) {EXPECT_LE(q[j].lo,original.q[j]);EXPECT_GE(q[j].hi,original.q[j]);}
  EXPECT_GE(original.pad,c::remainder(s,c::I(9.8)).lo);EXPECT_GT(c::curvature(s,c::I(9.8,9.805),.03),.03);
}
TEST(RowChord,ConcaveMaximumCoversInteriorAndBothEnds)
{
  EXPECT_EQ(c::maximum(1.,2.,0.,c::I(.005)),2.);EXPECT_EQ(c::maximum(1.,2.,1.,c::I(.005)),2.);
  const double bound=c::maximum(1.,1.,8.,c::I(.5));EXPECT_GE(bound,1.25);EXPECT_LT(bound,1.25000000001);
}
TEST(RowChord,MaximumCoversAllSampledTimes)
{
  for(double a:{-.004,.001,.01}) {for(double b:{-.003,.001,.011}) {for(double M:{.1,3.,100.}) {
    const double bound=c::maximum(a,b,M,c::I(.005));for(int k=0;k<=100;++k) {const double t=k/100.;EXPECT_GE(bound+1e-15,(1-t)*a+t*b+M*.005*.005*t*(1-t)/2.);}
  }}}
}
TEST(RowChord,RejectsBadParametersAndRounding)
{
  EXPECT_THROW(c::maximum(0.,0.,-1.,c::I(.005)),std::invalid_argument);
  EXPECT_THROW(c::maximum(0.,0.,1.,c::I(0.)),std::invalid_argument);
  c::Specification s;s.scale={1.,1.};EXPECT_THROW(c::analytic(s,c::I(),1),std::invalid_argument);
  const int saved=std::fegetround();std::fesetround(FE_UPWARD);EXPECT_THROW(c::maximum(0.,0.,1.,c::I(.005)),std::runtime_error);std::fesetround(saved);
}
TEST(RowChord,TinyCurvatureDoesNotOverflowReciprocal)
{EXPECT_GE(c::maximum(0.,0.,std::numeric_limits<double>::denorm_min(),c::I(.005)),0.);}
TEST(RowChord,GeometryWrapperSharesOldFlatFormulaAndRejectsInvalidCell)
{
  native_continuous_offline::Cell cell{};cell.left=.155;cell.right=.16;const std::array<c::I,3> angle{};
  const double bound=persistent_forest_offline::ideal_gap_budget(angle,cell);EXPECT_GT(bound,0.);EXPECT_LT(bound,1e-8);
  cell.error[2][0]=c::I(-.003,.003);EXPECT_GT(persistent_forest_offline::ideal_gap_budget(angle,cell),.003);
  cell.left=.2;EXPECT_THROW(persistent_forest_offline::ideal_gap_budget(angle,cell),std::invalid_argument);
}
TEST(RowChord,GeometryRejectsNonfiniteAndFlushToZero)
{
  native_continuous_offline::Cell cell{};cell.right=.005;const std::array<c::I,3> angle{};cell.error[0][0].lo=NAN;
  EXPECT_THROW(persistent_forest_offline::ideal_gap_budget(angle,cell),std::invalid_argument);cell.error[0][0]=c::I();const auto saved=_mm_getcsr();_mm_setcsr(saved|0x8000);
  EXPECT_THROW(persistent_forest_offline::ideal_gap_budget(angle,cell),std::runtime_error);_mm_setcsr(saved);
}
