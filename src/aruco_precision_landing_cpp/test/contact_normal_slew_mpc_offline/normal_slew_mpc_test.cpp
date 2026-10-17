// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <fstream>
#include <Eigen/Cholesky>
#include "normal_slew_mpc.hpp"
#include "../contact_physical_contact_offline/physical_contact_contract.hpp"
#include "frozen_normal_ack.hpp"
#include "frozen_normal_inputs.hpp"
#include "frozen_contact_boundary.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
TerminalNominalState ack_state()
{
  const auto & v=frozen_normal_ack::state;TerminalNominalState x;
  x.position_com_ned_m={v[0],v[1],v[2]};x.velocity_com_ned_mps={v[3],v[4],v[5]};x.orientation_body_frd_to_ned={v[6],v[7],v[8],v[9]};return x;
}
TerminalDeckNode deck_state()
{TerminalDeckNode d;const auto & p=frozen_normal_ack::deck_p;d.position_ned_m={p[0],p[1],p[2]};d.orientation_deck_up_to_ned={0.,1.,0.,0.};return d;}
TerminalNominalControl actual_previous()
{const auto & v=frozen_normal_ack::previous;return {v[0],Eigen::Vector3d(v[1],v[2],v[3])};}
Eigen::Vector3d measured_omega()
{const auto & v=frozen_normal_ack::state;return {v[10],v[11],v[12]};}
}
TEST(NormalSlewMpc, SameFrozenBoundaryFailureContinuesWithoutMovingStateOrTarget)
{
  const auto & a=frozen_contact_boundary::state;PostcaptureState state;
  state.physical.position_com_ned_m={a[0],a[1],a[2]};state.physical.velocity_com_ned_mps={a[3],a[4],a[5]};
  state.physical.orientation_body_frd_to_ned={a[6],a[7],a[8],a[9]};state.omega_body_radps={a[10],a[11],a[12]};
  const auto & cu=frozen_contact_boundary::control;const auto & pr=frozen_contact_boundary::previous;
  const TerminalNominalControl u{cu[0],Eigen::Vector3d(cu[1],cu[2],cu[3])},old{pr[0],Eigen::Vector3d(pr[1],pr[2],pr[3])};
  const auto m=TerminalNominalModel::synthetic_development_parameters();for(int j=0;j<33;++j){ASSERT_DOUBLE_EQ(TerminalNominalModel::pack_parameters(m)[j],frozen_contact_boundary::physical[j]);}
  TerminalSyntheticDeckParameters motion;const auto & origin=frozen_contact_boundary::origin;motion.origin_ned_m={origin[0],origin[1],origin[2]};
  const auto & trans=frozen_contact_boundary::translation;motion.translation_velocity_ned_mps={trans[0],trans[1],trans[2]};
  motion.heave_amplitude_m=frozen_contact_boundary::heave[0];motion.heave_angular_frequency_radps=frozen_contact_boundary::heave[1];motion.heave_phase_rad=frozen_contact_boundary::heave[2];
  motion.roll_amplitude_rad=frozen_contact_boundary::roll[0];motion.roll_angular_frequency_radps=frozen_contact_boundary::roll[1];motion.roll_phase_rad=frozen_contact_boundary::roll[2];
  motion.pitch_amplitude_rad=frozen_contact_boundary::pitch[0];motion.pitch_angular_frequency_radps=frozen_contact_boundary::pitch[1];motion.pitch_phase_rad=frozen_contact_boundary::pitch[2];
  PostcaptureStep first;const double t=frozen_contact_boundary::time,dt=frozen_contact_boundary::dt;
  ASSERT_TRUE(ContactPostcaptureEvaluator::step(state,u,old,m,{},motion,t,dt,&first))<<first.failure;EXPECT_FALSE(first.first_contact);EXPECT_FALSE(first.next.contacted);
  PostcaptureEvaluation value;ASSERT_TRUE(ContactPostcaptureEvaluator::evaluate(first.next,u,old,m,{},motion,t+dt,&value));EXPECT_GT(*std::min_element(value.original.gap_m.begin(),value.original.gap_m.end()),0.);
  PostcaptureStep second;ASSERT_TRUE(ContactPostcaptureEvaluator::step(first.next,u,old,m,{},motion,t+dt,dt,&second))<<second.failure;EXPECT_TRUE(second.first_contact);EXPECT_TRUE(second.next.contacted);EXPECT_GE(second.event_time_s,t+dt);EXPECT_LE(second.precontact_duration_s,1e-10);
}
TEST(NormalSlewMpc, ThreeOldTraceInputsRemainByteIdenticalAndAmbiguousPolicyRejected)
{
  const auto & a=frozen_trace_initial::state;TerminalNominalState initial;initial.position_com_ned_m={a[0],a[1],a[2]};initial.velocity_com_ned_mps={a[3],a[4],a[5]};initial.orientation_body_frd_to_ned={a[6],a[7],a[8],a[9]};
  const auto & v=frozen_trace_initial::control;const auto & p=frozen_trace_initial::previous;
  const TerminalNominalControl u{v[0],Eigen::Vector3d(v[1],v[2],v[3])},old{p[0],Eigen::Vector3d(p[1],p[2],p[3])};
  TerminalSyntheticDeckParameters motion;const auto & origin=frozen_trace_initial::origin;motion.origin_ned_m={origin[0],origin[1],origin[2]};const auto & trans=frozen_trace_initial::translation;motion.translation_velocity_ned_mps={trans[0],trans[1],trans[2]};
  motion.heave_amplitude_m=frozen_trace_initial::heave[0];motion.heave_angular_frequency_radps=frozen_trace_initial::heave[1];motion.heave_phase_rad=frozen_trace_initial::heave[2];
  motion.roll_amplitude_rad=frozen_trace_initial::roll[0];motion.roll_angular_frequency_radps=frozen_trace_initial::roll[1];motion.roll_phase_rad=frozen_trace_initial::roll[2];motion.pitch_amplitude_rad=frozen_trace_initial::pitch[0];motion.pitch_angular_frequency_radps=frozen_trace_initial::pitch[1];motion.pitch_phase_rad=frozen_trace_initial::pitch[2];
  const auto m=TerminalNominalModel::synthetic_development_parameters();const std::array<const char *,3> expected{{frozen_normal_inputs::expected_0,frozen_normal_inputs::expected_1,frozen_normal_inputs::expected_2}};
  for(int i=0;i<3;++i){const auto name="old_trace_"+std::to_string(i);{
      actual_contact::Trace trace(name,initial,m,motion,frozen_trace_initial::epoch,u,old,frozen_trace_initial::cache_time,frozen_trace_initial::adoption,i==0?8.:physical_contact::frequency_radps,i==2,false);
    }
    std::ifstream file(name+"_contact_input.json");const std::string actual((std::istreambuf_iterator<char>(file)),{});EXPECT_EQ(actual,expected[i]);
  }
  EXPECT_THROW((actual_contact::Trace("ambiguous_policy",initial,m,motion,frozen_trace_initial::epoch,u,old,frozen_trace_initial::cache_time,frozen_trace_initial::adoption,8.,true,true)),std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists("ambiguous_policy_contact_input.json"));
}
TEST(NormalSlewMpc, OriginalActualAckProducesReachableJointPlan)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();
  for(int j=0;j<33;++j){ASSERT_DOUBLE_EQ(TerminalNominalModel::pack_parameters(m)[j],frozen_normal_ack::physical[j]);}
  normal_slew::Controller controller;const auto u=controller.request(ack_state(),measured_omega(),deck_state(),m,actual_previous(),frozen_normal_ack::time,frozen_normal_ack::capture,.03,true);
  normal_slew::write_evidence(std::cout,controller.evidence());ASSERT_TRUE(u)<<controller.evidence().reason;
  const auto & e=controller.evidence();EXPECT_EQ(e.mode,"SOLVE");EXPECT_EQ(e.window.size(),16U);EXPECT_GE(e.raw_plan.size(),3U);EXPECT_LE(e.raw_plan.size(),18U);EXPECT_EQ(e.status,1);
  for(std::size_t i=0;i<e.window.size();++i){
    const auto & w=e.window[i];ASSERT_EQ(w.prefix.size(),std::min(i,std::size_t{3}));auto old=actual_previous();
    for(std::size_t j=0;j<w.prefix.size();++j){const auto step=actual_contact::bounded_actual_position_control(old,{old.collective_thrust_n-3.*w.holds[j]/.05,Eigen::Vector3d::Zero()},w.holds[j],true);ASSERT_TRUE(step);EXPECT_DOUBLE_EQ(w.prefix[j],step->collective_thrust_n);old=*step;}
  }
  const auto selected=std::find_if(e.window.begin(),e.window.end(),[](const auto & w){return w.valid;});ASSERT_NE(selected,e.window.end());EXPECT_DOUBLE_EQ(e.target_s,selected->target_s);
  EXPECT_LE(e.primal_violation,1e-8);EXPECT_LE(e.stationarity,1e-8);
  EXPECT_GE(e.first_s,frozen_normal_ack::capture+.020);EXPECT_LE(e.first_s,frozen_normal_ack::capture+.900);EXPECT_LE(std::abs(e.first_velocity_mps),.010);
  ASSERT_TRUE(e.governed);EXPECT_LE(std::abs(e.governed->collective_thrust_n-actual_previous().collective_thrust_n),1.8);
  const auto values=e.A*e.x;for(int j=0;j<values.size();++j){EXPECT_GE(values[j],e.lower[j]-1e-8);EXPECT_LE(values[j],e.upper[j]+1e-8);}
  Eigen::LLT<Eigen::MatrixXd> llt(e.P);EXPECT_EQ(llt.info(),Eigen::Success);
}
TEST(NormalSlewMpc, RecedingPlanAndTwoOrderedTailCommandsUseActualState)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto d=deck_state();auto x=ack_state();auto old=actual_previous();auto omega=measured_omega();
  normal_slew::Controller controller;double time=frozen_normal_ack::time,target=INFINITY;int solves=0,tails=0,steps=0;
  for(int k=0;k<18&&time<target-1e-10;++k){const double hold=k==0?.03:.05;
    const auto u=controller.request(x,omega,d,m,old,time,frozen_normal_ack::capture,hold,true);ASSERT_TRUE(u)<<k<<":"<<controller.evidence().reason;
    const auto & e=controller.evidence();solves+=e.mode=="SOLVE";tails+=e.mode=="TAIL";ASSERT_TRUE(e.governed);target=e.target_s;++steps;
    TerminalNominalState next;ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,*e.governed,m,hold,&next));x=next;omega.setZero();old=*e.governed;time+=hold;
  }
  EXPECT_EQ(solves,steps-2);EXPECT_EQ(tails,2);EXPECT_NEAR(time,target,1e-10);
  EXPECT_NEAR(x.velocity_com_ned_mps.z(),.005,1e-8);
  const auto u=controller.request(x,omega,d,m,old,time,frozen_normal_ack::capture,.05,true);ASSERT_TRUE(u)<<controller.evidence().reason;EXPECT_EQ(controller.evidence().mode,"PRELOAD");
}
TEST(NormalSlewMpc, OriginalMidpointFailureRetainedWithBoundedFarkasEvidence)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();std::vector<double> h(9,.05);h[0]=.03;
  const auto e=normal_slew::audit_fixed_plan(ack_state(),deck_state(),m,actual_previous(),h,frozen_normal_ack::time);
  std::ofstream out("fixed_midpoint_qp.jsonl");normal_slew::write_evidence(out,e);out.close();
  ASSERT_EQ(e.status,3);ASSERT_EQ(e.certificate.size(),e.A.rows());
  const Eigen::VectorXd residual=e.A.transpose()*e.certificate;double bound=0.,minimum=0.;
  for(int i=0;i<e.certificate.size();++i){bound+=(e.certificate[i]>=0.?e.upper[i]:e.lower[i])*e.certificate[i];}
  for(int j=0;j<residual.size();++j){minimum+=30.*std::min(0.,residual[j]);}
  EXPECT_LT(bound,minimum);
}
TEST(NormalSlewMpc, CacheResetAndMeasurementMismatchCannotBecomeFreshSolve)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto d=deck_state();const auto x=ack_state();
  for(int fault=0;fault<3;++fault){
    normal_slew::Controller c;ASSERT_TRUE(c.request(x,measured_omega(),d,m,actual_previous(),frozen_normal_ack::time,frozen_normal_ack::capture,.03,true));
    auto u=*c.evidence().governed;TerminalNominalState next;ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,u,m,.03,&next));
    double time=frozen_normal_ack::time+.03;if(fault==0){next.position_com_ned_m.x()+=1e-7;}else if(fault==1){u.collective_thrust_n=14.715;}else{time+=.001;}
    EXPECT_FALSE(c.request(next,Eigen::Vector3d::Zero(),d,m,u,time,frozen_normal_ack::capture,.05,true));
    EXPECT_NE(c.evidence().reason.find("MISMATCH"),std::string::npos);
  }
}
TEST(NormalSlewMpc, InvalidUnsupportedOrLateFirstInputRejected)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto x=ack_state();const auto d=deck_state();
  const auto attempt=[&](TerminalNominalState state,TerminalDeckNode deck,TerminalNominalControl old,double time,double hold,bool confirmed){normal_slew::Controller c;return c.request(state,measured_omega(),deck,m,old,time,frozen_normal_ack::capture,hold,confirmed);};
  EXPECT_FALSE(attempt(x,d,actual_previous(),frozen_normal_ack::time,.03,false));
  auto bad=x;bad.position_com_ned_m.x()=NAN;EXPECT_FALSE(attempt(bad,d,actual_previous(),frozen_normal_ack::time,.03,true));
  auto moving=d;moving.velocity_ned_mps.x()=.1;EXPECT_FALSE(attempt(x,moving,actual_previous(),frozen_normal_ack::time,.03,true));
  auto old=actual_previous();old.collective_thrust_n=31.;EXPECT_FALSE(attempt(x,d,old,frozen_normal_ack::time,.03,true));
  EXPECT_FALSE(attempt(x,d,actual_previous(),frozen_normal_ack::time+.1,.03,true));
  for(double hold:std::array<double,4>{0.,-.01,.051,NAN}){EXPECT_FALSE(attempt(x,d,actual_previous(),frozen_normal_ack::time,hold,true));}
}
}  // namespace aruco_precision_landing_cpp
