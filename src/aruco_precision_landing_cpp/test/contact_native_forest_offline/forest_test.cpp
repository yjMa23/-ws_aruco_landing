// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "forest.hpp"
#include "equilibrated.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
namespace a=aruco_precision_landing_cpp::native_forest_offline;
namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;
TEST(BatchLeaf,OriginalRootProblemExactlyPreserved)
{
  f::FixedLeaf old(2,1000.,.1,.026);a::History h{{1000.,.1,.026},{1000.05,.11,.026},{1000.1,.12,.026}};
  old.append(h[1].time,h[1].value,h[1].epsilon);old.append(h[2].time,h[2].value,h[2].epsilon);
  f::FixedLeaf batch(old.spec(),h,{7,{},{}});EXPECT_EQ(old.problem().a,batch.problem().a);EXPECT_EQ(old.problem().b,batch.problem().b);
  EXPECT_EQ(batch.samples(),3u);const auto q=old.direction(1000.1,.05,0).q;
  EXPECT_NEAR(old.support(q).final_bound,batch.support(q).final_bound,1e-9);
}
TEST(BatchLeaf,InvalidHistoryAndExtraRejected)
{
  f::FixedLeaf old(0,1000.,0.,.02);const auto s=old.spec();
  EXPECT_THROW((f::FixedLeaf(s,{}, {2,{},{}})),std::invalid_argument);
  EXPECT_THROW((f::FixedLeaf(s,{{1000.,0.,.02},{999.,0.,.02}}, {2,{},{}})),std::invalid_argument);
  EXPECT_THROW((f::FixedLeaf(s,{{1000.,0.,.02}}, {7,{},{}})),std::invalid_argument);
  auto bad=s;bad.reference=std::numeric_limits<double>::infinity();
  EXPECT_THROW((f::FixedLeaf(bad,{{1000.,0.,.02}}, {2,{},{}})),std::invalid_argument);
}
TEST(NativeForest,AffineCompleteAndAnalyticTruth)
{
  a::History h;for(int i=0;i<10;++i) {const double t=.1*i;h.push_back({t,.3+.1*t,.01});}
  int nodes=0;const auto r=a::solve_axis(0,h,.9,[&](const a::Json & x) {++nodes;EXPECT_EQ(x["kind"],"RETAINED");});
  ASSERT_TRUE(r["complete"].get<bool>());EXPECT_EQ(nodes,1);EXPECT_EQ(r["nodes"],1);
  for(int k=0;k<3;++k) {
    const double t=.9+std::array<double,3>{.05,.25,1.}[k];EXPECT_LE(r["lower"][0][k].get<double>(),.3+.1*t);EXPECT_GE(r["upper"][0][k].get<double>(),.3+.1*t);
  }
}
TEST(NativeForest,InconsistentInputCannotProduceForecast)
{
  a::History h{{0.,0.,.01},{.1,0.,.01},{.2,100.,.01},{.3,0.,.01}};
  const auto r=a::solve_axis(0,h,.3,[](const a::Json &) {});EXPECT_FALSE(r["complete"].get<bool>());EXPECT_TRUE(r["retained"].empty());
}
TEST(NativeForest,HarmonicFullCoverAndThreeDerivatives)
{
  a::History h;for(int i=0;i<10;++i) {const double t=.1*i;h.push_back({t,.1*std::sin(.7*t)+.02*(std::cos(.7*t)-1.),.02});}
  const auto r=a::solve_axis(2,h,.9,[](const a::Json &) {});ASSERT_TRUE(r["complete"].get<bool>());EXPECT_LE(r["nodes"].get<int>(),8191);
  bool member=false;for(const auto & leaf:r["retained"]) {member|=leaf["interval"][0].get<double>()<=.7 && leaf["interval"][1].get<double>()>=.7;EXPECT_LE(leaf["cap"].get<double>(),1.);}
  EXPECT_TRUE(member);
  for(int k=0;k<3;++k) {
    const double t=.9+std::array<double,3>{.05,.25,1.}[k];const std::array<double,3> value{.1*std::sin(.7*t)+.02*(std::cos(.7*t)-1.),.07*std::cos(.7*t)-.014*std::sin(.7*t),-.049*std::sin(.7*t)-.0098*std::cos(.7*t)};
    for(int j=0;j<3;++j) {EXPECT_LE(r["lower"][j][k].get<double>(),value[j]);EXPECT_GE(r["upper"][j][k].get<double>(),value[j]);}
  }
}
TEST(Equilibrated,SameOriginalSupportAndReversibleScaling)
{
  using P=aruco_precision_landing_cpp::native_support_offline::Problem;
  const P p{2,{1e-8,0.,0.,1e8},{2e-9,3e7}};const auto r=a::retry_equilibrated(p,{3.,1.},false);
  ASSERT_TRUE(r.mapped.valid);EXPECT_GE(r.mapped.certified_bound,.9);EXPECT_LT(r.mapped.certified_bound,.9+1e-6);
  for(std::size_t i=0;i<p.b.size();++i) {
    EXPECT_DOUBLE_EQ(p.b[i]*r.row_scales[i]/r.row_scales[i],p.b[i]);
    for(int j=0;j<2;++j) {EXPECT_DOUBLE_EQ(p.a[2*i+j]*r.row_scales[i]/r.row_scales[i],p.a[2*i+j]);}
  }
}
TEST(Equilibrated,OriginalPhaseLowerAndNoScaledSlackConfusion)
{
  using P=aruco_precision_landing_cpp::native_support_offline::Problem;
  const auto r=a::retry_equilibrated(P{1,{1e-8,-1e8},{-5e-9,-5e7}},{},true);
  ASSERT_TRUE(r.mapped.valid);EXPECT_GT(r.mapped.certified_bound,0.);EXPECT_TRUE(r.mapped.primal.empty());EXPECT_FALSE(r.raw.primal.empty());
  EXPECT_LE(r.mapped.certified_bound,1.01e-8);
}
TEST(Equilibrated,InvalidBoundaryRejectedBeforeAccess)
{
  using P=aruco_precision_landing_cpp::native_support_offline::Problem;
  EXPECT_THROW(a::retry_equilibrated(P{0,{},{}},{},false),std::invalid_argument);
  EXPECT_THROW(a::retry_equilibrated(P{1,{},{1.}},{1.},false),std::invalid_argument);
  EXPECT_THROW(a::retry_equilibrated(P{1,{1.},{1.}},{},false),std::invalid_argument);
}
TEST(PreciseSupport,BoxAppendZeroAndInvalidDirection)
{
  f::solver::Session model({2,{},{}},{});const auto box=model.support_precise({1.,-2.});
  EXPECT_EQ(box.stop,f::solver::Stop::kNumericOptimum);EXPECT_GE(box.certificate.bound,3.);EXPECT_LT(box.certificate.bound,3.+1e-12);
  model.append({2,{1.,1.},{.2}});const auto cut=model.support_precise({1.,1.});
  EXPECT_EQ(cut.stop,f::solver::Stop::kNumericOptimum);EXPECT_GE(cut.certificate.bound,.2);EXPECT_LT(cut.certificate.bound,.2+1e-12);
  EXPECT_EQ(model.support_precise({0.,0.}).stop,f::solver::Stop::kZero);
  EXPECT_THROW(model.support_precise({1.}),std::invalid_argument);
}
