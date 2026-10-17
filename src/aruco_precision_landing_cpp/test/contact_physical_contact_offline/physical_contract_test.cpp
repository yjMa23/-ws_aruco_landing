// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "physical_contact_contract.hpp"
#include "../contact_actual_contact_offline/contact_continuation.hpp"
namespace aruco_precision_landing_cpp
{
TEST(PhysicalContactContract, WindowFrozenFromHandshakeAndDwellNotOldContact)
{
  const double tc=1014.55,end=tc+1.,lo=tc+.020,hi=tc+1.-.100;
  EXPECT_TRUE(physical_contact::sampled_window_accepted(tc,lo,lo+.100,end));
  EXPECT_TRUE(physical_contact::sampled_window_accepted(tc,hi,end,end));
  for(double first:{std::nextafter(lo,-INFINITY),std::nextafter(hi,INFINITY),tc}){
    EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,end,end));
  }
  EXPECT_DOUBLE_EQ(physical_contact::approach_s,1.-.020-.100);
  EXPECT_DOUBLE_EQ(physical_contact::frequency_radps,8./(1.-.020-.100));
}
TEST(PhysicalContactContract, InvalidMissingReversedAndExtendedEndRejected)
{
  const double tc=1014.55,first=tc+.5,end=tc+1.;
  EXPECT_FALSE(physical_contact::sampled_window_accepted(std::nullopt,first,end,end));
  for(double invalid:std::array<double,4>{-1.,NAN,INFINITY,-INFINITY}){
    EXPECT_FALSE(physical_contact::sampled_window_accepted(invalid,first,end,end));
    EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,invalid,end,end));
    EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,invalid,end));
    EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,end,invalid));
  }
  EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,first-.001,end));
  EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,first+.099,end));
  EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,end+.001,end));
  EXPECT_FALSE(physical_contact::sampled_window_accepted(tc,first,end,std::nextafter(end,INFINITY)));
}
TEST(PhysicalContactControl, FixedTimeNormalizedFormulaAndOriginalDefault)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x;x.position_com_ned_m={.02,-.01,-.207};x.velocity_com_ned_mps.z()=-.073;
  const Eigen::Vector3d omega(.0002,0.,0.);TerminalDeckNode deck;deck.orientation_deck_up_to_ned={0.,1.,0.,0.};
  const auto old=actual_contact::normal_feedback_request(x,omega,deck,m);
  const auto explicit_old=actual_contact::normal_feedback_request(x,omega,deck,m,8.);
  ASSERT_TRUE(old);ASSERT_TRUE(explicit_old);
  EXPECT_EQ(TerminalNominalModel::pack_control(*old),TerminalNominalModel::pack_control(*explicit_old));
  const double wn=physical_contact::frequency_radps;
  const auto u=actual_contact::normal_feedback_request(x,omega,deck,m,wn);ASSERT_TRUE(u);
  const auto arm=m.r_bc_body_m-m.r_bg_body_m;
  const double gap=-(x.position_com_ned_m+x.orientation_body_frd_to_ned*arm).z();
  const double speed=-(x.velocity_com_ned_mps+x.orientation_body_frd_to_ned*omega.cross(arm)).z();
  const double expected=m.mass_kg*(m.gravity_mps2-wn*wn*gap-2.*wn*speed)-.1;
  EXPECT_NEAR(u->collective_thrust_n,expected,1e-12);
  EXPECT_LT(u->collective_thrust_n,old->collective_thrust_n);
  for(double invalid:std::array<double,4>{0.,-1.,NAN,INFINITY}){
    EXPECT_FALSE(actual_contact::normal_feedback_request(x,omega,deck,m,invalid));
  }
}
}  // namespace aruco_precision_landing_cpp
