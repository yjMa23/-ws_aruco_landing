// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_gap.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <random>
namespace a=aruco_precision_landing_cpp::native_gap_offline;
namespace c=aruco_precision_landing_cpp;
namespace
{
Eigen::Quaterniond deck_rotation(const Eigen::Vector3d & t)
{return Eigen::Quaterniond(Eigen::AngleAxisd(std::acos(-1.),Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(t[0],Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(t[1],Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(t[2],Eigen::Vector3d::UnitY()));}
c::ContactUncertaintyInput input()
{
  c::ContactUncertaintyInput i;i.parameters=c::TerminalNominalModel::synthetic_development_parameters();
  i.deck.orientation_deck_up_to_ned=Eigen::Quaterniond(0.,1.,0.,0.);
  i.state.position_com_ned_m=Eigen::Vector3d(0.,0.,-.005)-(i.parameters.r_bc_body_m-i.parameters.r_bg_body_m);
  i.control.collective_thrust_n=i.parameters.mass_kg*i.parameters.gravity_mps2;i.previous_control=i.control;
  i.uav={.0001,.0001,.0001,.0001};i.deck_error={.05,.0001,.0001,.0001};
  i.uav_motion={1.,5.,1.,1.};i.deck_motion={2.,5.,3.,1.};i.thrust_error_n=.001;return i;
}
a::Native native()
{a::Native n;n.error={{{-.01,.01},{-.01,.01},{-.0001,.0001},{0.,0.},{0.,0.},{0.,0.}}};return n;}
}
TEST(NativeGap, RefinesNormalWithoutShrinkingWidePositionBall)
{
  const auto i=input();const auto r=a::evaluate(i,native());ASSERT_EQ(r.status,a::Status::kAccepted);
  EXPECT_LT(r.base.terminal_lower[0],0.);EXPECT_GT(r.margins.terminal_lower[0],0.);
  EXPECT_GT(r.margins.terminal_lower[20],0.);EXPECT_TRUE(r.margins.feasible);
  for(const auto & g:r.gap) {EXPECT_GT(g[0],0.);EXPECT_LT(g[1],.01);}
  EXPECT_DOUBLE_EQ(i.deck_error.position_m,.05);
}
TEST(NativeGap, AllOther39And42ComponentsStayExact)
{
  const auto r=a::evaluate(input(),native());ASSERT_EQ(r.status,a::Status::kAccepted);
  for(int j=0;j<39;++j) {if(j>=20 || j%5!=0) {EXPECT_DOUBLE_EQ(r.margins.path_lower[j],r.base.path_lower[j]);}}
  for(int j=0;j<42;++j) {if(!((j<20 && j%5==0) || (j>=20 && j<24))) {EXPECT_DOUBLE_EQ(r.margins.terminal_lower[j],r.base.terminal_lower[j]);}}
}
TEST(NativeGap, GeneralYawActualTiltAndAsymmetricErrors)
{
  auto i=input();auto n=native();n.angles={.7,.12,-.08};i.deck.orientation_deck_up_to_ned=deck_rotation(n.angles);
  i.state.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(-.3,Eigen::Vector3d::UnitZ()));
  i.state.position_com_ned_m={.2,-.3,-.5};i.deck.position_ned_m={-.1,.4,.1};i.deck_error.orientation_rad=.02;
  n.error[3]={-.002,.001};n.error[4]={-.001,.002};n.error[5]={-.003,.001};const auto r=a::evaluate(i,n);ASSERT_EQ(r.status,a::Status::kAccepted);
  std::mt19937 rng(1567);std::uniform_real_distribution<double> unit(0.,1.);
  for(int sample=0;sample<164;++sample) {
    auto state=i.state;auto deck=i.deck;Eigen::Vector3d angles=n.angles;
    for(int j=0;j<6;++j) {
      const double f=sample<64?((sample>>j)&1):unit(rng),e=n.error[j][0]+f*(n.error[j][1]-n.error[j][0]);
      if(j<3) {deck.position_ned_m[j]+=e;}else {angles[j-3]+=e;}
    }
    deck.orientation_deck_up_to_ned=deck_rotation(angles);const auto actual=c::TerminalNominalModel::contact_output(state,i.control,deck,i.parameters);ASSERT_TRUE(actual.valid);
    for(int k=0;k<4;++k) {EXPECT_GE(actual.output.support_points[k].signed_gap_m,r.gap[k][0]-1e-12);EXPECT_LE(actual.output.support_points[k].signed_gap_m,r.gap[k][1]+1e-12);}
  }
}
TEST(NativeGap, TimeAndUavUncertaintyCannotNarrowGap)
{
  const auto first=a::evaluate(input(),native());auto i=input();i.time_error_s=.002;const auto second=a::evaluate(i,native());ASSERT_EQ(second.status,a::Status::kAccepted);
  for(int k=0;k<4;++k) {EXPECT_LE(second.gap[k][0],first.gap[k][0]);EXPECT_GE(second.gap[k][1],first.gap[k][1]);}
}
TEST(NativeGap, ElevatedActualStateStillRejectedWithoutProjection)
{
  auto i=input();i.state.position_com_ned_m.z()-=5.;const auto before=i.state.position_com_ned_m;const auto r=a::evaluate(i,native());ASSERT_EQ(r.status,a::Status::kAccepted);EXPECT_FALSE(r.margins.feasible);
  EXPECT_LT(r.margins.terminal_lower[20],0.);EXPECT_EQ(i.state.position_com_ned_m,before);
}
TEST(NativeGap, NativeMustBeInsideOriginalBalls)
{
  auto i=input();i.deck_error.position_m=.001;auto r=a::evaluate(i,native());EXPECT_EQ(r.status,a::Status::kNotContained);EXPECT_FALSE(r.margins.valid);
  i=input();i.deck_error.orientation_rad=.00001;auto n=native();n.error[3]={-.01,.01};r=a::evaluate(i,n);EXPECT_EQ(r.status,a::Status::kNotContained);EXPECT_FALSE(r.margins.valid);
}
TEST(NativeGap, InvalidNativeAndBaseRejected)
{
  auto n=native();n.error[0]={1.,-1.};EXPECT_EQ(a::evaluate(input(),n).status,a::Status::kInvalidNative);
  n=native();n.angles.x()=std::numeric_limits<double>::quiet_NaN();EXPECT_EQ(a::evaluate(input(),n).status,a::Status::kInvalidNative);
  auto i=input();i.state.orientation_body_frd_to_ned.w()=2.;EXPECT_EQ(a::evaluate(i,native()).status,a::Status::kBaseRejected);
}
