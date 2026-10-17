// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "geometric_preload_request.hpp"
#include "frozen_near_contact.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
TerminalDeckNode static_deck()
{TerminalDeckNode d;d.orientation_deck_up_to_ned={0.,1.,0.,0.};return d;}
TerminalNominalState measured_gap(const TerminalNominalParameters & m,double gap)
{
  TerminalNominalState x;
  x.position_com_ned_m.z()=-(m.support_points_body_m[0]-m.r_bg_body_m).z()-gap;
  x.velocity_com_ned_mps.z()=.01;return x;
}
}
TEST(GeometricPreloadControl, OriginalFrozenNearContactInputSwitchesWithoutReplacingPrevious)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();
  for(int j=0;j<33;++j){ASSERT_DOUBLE_EQ(TerminalNominalModel::pack_parameters(m)[j],frozen_near_contact::physical[j]);}
  const auto & a=frozen_near_contact::state;TerminalNominalState x;
  x.position_com_ned_m={a[0],a[1],a[2]};x.velocity_com_ned_mps={a[3],a[4],a[5]};
  x.orientation_body_frd_to_ned={a[6],a[7],a[8],a[9]};const Eigen::Vector3d omega(a[10],a[11],a[12]);
  auto deck=static_deck();const auto & p=frozen_near_contact::deck_p;deck.position_ned_m={p[0],p[1],p[2]};
  const auto original=actual_contact::normal_feedback_request(x,omega,deck,m,physical_contact::frequency_radps);ASSERT_TRUE(original);
  for(int j=0;j<4;++j){EXPECT_DOUBLE_EQ(TerminalNominalModel::pack_control(*original)[j],frozen_near_contact::old_requested[j]);}
  bool latched=false;const auto u=geometric_preload::request(x,omega,deck,m,true,&latched);ASSERT_TRUE(u);EXPECT_TRUE(latched);
  const double expected=(m.mass_kg*m.gravity_mps2-.1)/x.orientation_body_frd_to_ned.toRotationMatrix()(2,2);
  EXPECT_NEAR(u->collective_thrust_n,expected,1e-12);EXPECT_NE(u->collective_thrust_n,original->collective_thrust_n);
  const auto & v=frozen_near_contact::previous;const TerminalNominalControl old{v[0],Eigen::Vector3d(v[1],v[2],v[3])};
  const auto governed=actual_contact::bounded_actual_position_control(old,*u,.05,true);ASSERT_TRUE(governed);
  EXPECT_EQ(TerminalNominalModel::pack_control(*governed),TerminalNominalModel::pack_control(*u));
}
TEST(GeometricPreloadControl, OutsideGeometryBandKeepsParentFixedFrequencyExactly)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto x=measured_gap(m,.01);const auto d=static_deck();
  bool latched=false;const auto u=geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched);
  const auto old=actual_contact::normal_feedback_request(x,Eigen::Vector3d::Zero(),d,m,physical_contact::frequency_radps);
  ASSERT_TRUE(u);ASSERT_TRUE(old);EXPECT_FALSE(latched);EXPECT_EQ(TerminalNominalModel::pack_control(*u),TerminalNominalModel::pack_control(*old));
}
TEST(GeometricPreloadControl, EveryFootApproachAndOriginalFootprintRequired)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto d=static_deck();
  auto x=measured_gap(m,.0015);x.orientation_body_frd_to_ned=Eigen::AngleAxisd(.005,Eigen::Vector3d::UnitY());
  bool latched=false;ASSERT_TRUE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched));EXPECT_FALSE(latched);
  x=measured_gap(m,.001);x.velocity_com_ned_mps.z()=-.01;
  ASSERT_TRUE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched));EXPECT_FALSE(latched);
  x.velocity_com_ned_mps.z()=.0001;
  ASSERT_TRUE(geometric_preload::request(x,{.01,0.,0.},d,m,true,&latched));EXPECT_FALSE(latched);
  x=measured_gap(m,-.001);
  ASSERT_TRUE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched));EXPECT_FALSE(latched);
  x=measured_gap(m,.001);x.position_com_ned_m.x()=m.deck_half_length_x_m+1.;
  ASSERT_TRUE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched));EXPECT_FALSE(latched);
}
TEST(GeometricPreloadControl, ExactZeroAndTwoMillimeterBoundariesNoEpsilon)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();auto x=measured_gap(m,0.);x.velocity_com_ned_mps.setZero();
  for(double gap:{0.,.002,std::nextafter(.002,INFINITY)}){
    auto d=static_deck();d.position_ned_m.z()=gap;bool latched=false;
    ASSERT_TRUE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched));EXPECT_EQ(latched,gap<=.002);
  }
}
TEST(GeometricPreloadControl, LatchPersistsThroughSeparationWithoutContactFeedback)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto d=static_deck();bool latched=false;
  auto x=measured_gap(m,.001);ASSERT_TRUE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched));ASSERT_TRUE(latched);
  x=measured_gap(m,.01);x.velocity_com_ned_mps.z()=-.01;
  const auto u=geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,&latched);ASSERT_TRUE(u);EXPECT_TRUE(latched);
  EXPECT_NEAR(u->collective_thrust_n,m.mass_kg*m.gravity_mps2-.1,1e-12);
}
TEST(GeometricPreloadControl, InvalidUnconfirmedAndUnsupportedInputsDoNotMutateLatch)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto d=static_deck();const auto x=measured_gap(m,.001);
  for(bool initial:{false,true}){
    bool latched=initial;EXPECT_FALSE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,false,&latched));EXPECT_EQ(latched,initial);
    auto bad=x;bad.position_com_ned_m.x()=NAN;EXPECT_FALSE(geometric_preload::request(bad,Eigen::Vector3d::Zero(),d,m,true,&latched));EXPECT_EQ(latched,initial);
    EXPECT_FALSE(geometric_preload::request(x,{NAN,0.,0.},d,m,true,&latched));EXPECT_EQ(latched,initial);
    auto motion=d;motion.velocity_ned_mps.x()=.1;EXPECT_FALSE(geometric_preload::request(x,Eigen::Vector3d::Zero(),motion,m,true,&latched));EXPECT_EQ(latched,initial);
    motion=d;motion.angular_velocity_deck_radps.x()=.1;EXPECT_FALSE(geometric_preload::request(x,Eigen::Vector3d::Zero(),motion,m,true,&latched));EXPECT_EQ(latched,initial);
    auto invalid=m;invalid.mass_kg=NAN;EXPECT_FALSE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,invalid,true,&latched));EXPECT_EQ(latched,initial);
  }
  EXPECT_FALSE(geometric_preload::request(x,Eigen::Vector3d::Zero(),d,m,true,nullptr));
}
}  // namespace aruco_precision_landing_cpp
