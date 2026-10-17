// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include "contact_continuation.hpp"
#include "frozen_native_slew_failure.hpp"
using namespace aruco_precision_landing_cpp;
TEST(ActualContactControl, OriginalScaledBoxSlewAndPositionConfirmation)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();
  for(double dt:{.03,.05})for(double thrust:{0.,14.715,30.}){
    TerminalNominalControl old{thrust,Eigen::Vector3d(.3,-.3,.1)};
    EXPECT_FALSE(actual_contact::force_bias_control(old,m,dt,false));
    const auto u=actual_contact::force_bias_control(old,m,dt,true);ASSERT_TRUE(u);
    const auto a=TerminalNominalModel::pack_control(old),b=TerminalNominalModel::pack_control(*u);
    const Eigen::Vector4d delta=Eigen::Vector4d(3.,.15,.15,.15)*(dt/.05);
    EXPECT_TRUE(((a-b).cwiseAbs().array()<=delta.array()).all());EXPECT_GE(b[0],0.);EXPECT_LE(b[0],30.);
  }
}
TEST(ActualContactControl, InvalidModelCacheAndClockCannotProduceCommand)
{
  auto m=TerminalNominalModel::synthetic_development_parameters();TerminalNominalControl old{14.715,Eigen::Vector3d::Zero()};
  for(double dt:{0.,-.01,.051,std::nan("")}){EXPECT_FALSE(actual_contact::force_bias_control(old,m,dt,true));}
  m.mass_kg=NAN;EXPECT_FALSE(actual_contact::force_bias_control(old,m,.05,true));
  m=TerminalNominalModel::synthetic_development_parameters();old.collective_thrust_n=31.;EXPECT_FALSE(actual_contact::force_bias_control(old,m,.05,true));
}
TEST(ActualContactControl, SameFrozenActualNativeFailureIsRejectedThenSafelyGoverned)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();
  for(int j=0;j<33;++j){ASSERT_DOUBLE_EQ(TerminalNominalModel::pack_parameters(m)[j],frozen_native_failure::physical[j]);}
  const auto as_control=[](const std::array<double,4> & v){return TerminalNominalControl{v[0],Eigen::Vector3d(v[1],v[2],v[3])};};
  const auto requested=as_control(frozen_native_failure::requested),previous=as_control(frozen_native_failure::previous);
  PostcaptureState s;const auto & v=frozen_native_failure::state;
  s.physical.position_com_ned_m={v[0],v[1],v[2]};s.physical.velocity_com_ned_mps={v[3],v[4],v[5]};
  s.physical.orientation_body_frd_to_ned={v[6],v[7],v[8],v[9]};s.omega_body_radps=requested.body_rate_sp_frd_radps;
  PostcaptureStep failed;ASSERT_FALSE(ContactPostcaptureEvaluator::step(s,requested,previous,m,{}, {},frozen_native_failure::time-1000.,frozen_native_failure::dt,&failed));
  EXPECT_EQ(failed.failure,"INVALID_INPUT");EXPECT_EQ(ContactPostcaptureEvaluator::pack(failed.next),ContactPostcaptureEvaluator::pack(s));
  const auto u=actual_contact::bounded_actual_position_control(previous,requested,frozen_native_failure::hold_s,true);ASSERT_TRUE(u);
  EXPECT_LE(std::abs(u->collective_thrust_n-previous.collective_thrust_n),3.);
  s.omega_body_radps=u->body_rate_sp_frd_radps;PostcaptureStep fixed;
  ASSERT_TRUE(ContactPostcaptureEvaluator::step(s,*u,previous,m,{}, {},frozen_native_failure::time-1000.,frozen_native_failure::dt,&fixed))<<fixed.failure;
}
#include "frozen_no_touch_ack.hpp"
TEST(ActualContactControl, SameFrozenNoTouchAckRequiresVelocityFeedbackNotFirstCommandOnly)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto & a=frozen_no_touch_ack::state;
  TerminalNominalState x;x.position_com_ned_m={a[0],a[1],a[2]};x.velocity_com_ned_mps={a[3],a[4],a[5]};x.orientation_body_frd_to_ned={a[6],a[7],a[8],a[9]};
  const Eigen::Vector3d omega(a[10],a[11],a[12]);TerminalDeckNode deck;deck.orientation_deck_up_to_ned={0.,1.,0.,0.};
  const auto request=actual_contact::normal_feedback_request(x,omega,deck,m);ASSERT_TRUE(request);
  const Eigen::Vector3d arm=m.r_bc_body_m-m.r_bg_body_m;
  const double gap=-(x.position_com_ned_m+x.orientation_body_frd_to_ned*arm).z();
  const double speed=-(x.velocity_com_ned_mps+x.orientation_body_frd_to_ned*omega.cross(arm)).z();
  const double expected=(m.mass_kg*(m.gravity_mps2-64.*gap-16.*speed)-.1)/x.orientation_body_frd_to_ned.toRotationMatrix()(2,2);
  EXPECT_NEAR(request->collective_thrust_n,expected,1e-12);EXPECT_LT(request->collective_thrust_n,m.mass_kg*m.gravity_mps2-.1);
  const auto & p=frozen_no_touch_ack::previous;TerminalNominalControl old{p[0],Eigen::Vector3d(p[1],p[2],p[3])};
  const auto u=actual_contact::bounded_actual_position_control(old,*request,.03,true);ASSERT_TRUE(u);
  for(int j=0;j<4;++j){EXPECT_DOUBLE_EQ(TerminalNominalModel::pack_control(*u)[j],frozen_no_touch_ack::old_governed[j]);}
}
TEST(ActualContactControl, FeedbackRejectsUnsupportedMotionInvalidStateAndUnsafeThrustDirection)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();TerminalNominalState x;x.position_com_ned_m={.02,-.01,-.207};
  TerminalDeckNode deck;deck.orientation_deck_up_to_ned={0.,1.,0.,0.};
  ASSERT_TRUE(actual_contact::normal_feedback_request(x,Eigen::Vector3d::Zero(),deck,m));
  auto d=deck;d.velocity_ned_mps.x()=.1;EXPECT_FALSE(actual_contact::normal_feedback_request(x,Eigen::Vector3d::Zero(),d,m));
  d=deck;d.angular_velocity_deck_radps.x()=.1;EXPECT_FALSE(actual_contact::normal_feedback_request(x,Eigen::Vector3d::Zero(),d,m));
  d=deck;d.orientation_deck_up_to_ned=Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitX())*d.orientation_deck_up_to_ned;EXPECT_FALSE(actual_contact::normal_feedback_request(x,Eigen::Vector3d::Zero(),d,m));
  auto y=x;y.velocity_com_ned_mps.z()=NAN;EXPECT_FALSE(actual_contact::normal_feedback_request(y,Eigen::Vector3d::Zero(),deck,m));
  EXPECT_FALSE(actual_contact::normal_feedback_request(x,Eigen::Vector3d(NAN,0,0),deck,m));
  y=x;y.orientation_body_frd_to_ned={0.,1.,0.,0.};EXPECT_FALSE(actual_contact::normal_feedback_request(y,Eigen::Vector3d::Zero(),deck,m));
  y=x;y.position_com_ned_m.z()=-10.;EXPECT_FALSE(actual_contact::normal_feedback_request(y,Eigen::Vector3d::Zero(),deck,m));
}
TEST(ActualContactAcceptance, OutsideWindowCannotPassEvenAfterSampledSettling)
{
  const double tc=1014.55,first=1015.3136605033707;
  EXPECT_FALSE(actual_contact::sampled_original_window_accepted(tc,first,first+.1));
  EXPECT_FALSE(actual_contact::sampled_original_window_accepted(tc,tc-.001,tc+.1));
  for(double event:{std::nextafter(tc,-INFINITY),std::nextafter(tc,INFINITY)}){
    EXPECT_FALSE(actual_contact::sampled_original_window_accepted(tc,event,tc+.1));
  }
  EXPECT_TRUE(actual_contact::sampled_original_window_accepted(tc,tc,tc+.1));
}
TEST(ActualContactAcceptance, MissingNonfiniteAndReversedEventsCannotPass)
{
  const double tc=1014.55;
  EXPECT_FALSE(actual_contact::sampled_original_window_accepted(std::nullopt,tc,tc+.1));
  for(double invalid:std::array<double,4>{-1.,NAN,INFINITY,-INFINITY}){
    EXPECT_FALSE(actual_contact::sampled_original_window_accepted(invalid,tc,tc+.1));
    EXPECT_FALSE(actual_contact::sampled_original_window_accepted(tc,invalid,tc+.1));
    EXPECT_FALSE(actual_contact::sampled_original_window_accepted(tc,tc,invalid));
  }
  EXPECT_FALSE(actual_contact::sampled_original_window_accepted(tc,tc,tc-.1));
}
