// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <fstream>
#include <iomanip>
#include <filesystem>
#include "../contact_observed_common_offline/observed_common_adapter.hpp"
#include "general_opportunity_input.hpp"
#include "terminal_nmpc_snapshot.hpp"
using namespace aruco_precision_landing_cpp;
namespace
{
using Purpose=ContactPredictionPurpose;using Status=ContactPredictionStatus;
std::string proof(){return ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256;}
observed_common::Source source(){const char * path=std::getenv("CONTACT_OBSERVED_EXPORT");if(!path){throw std::runtime_error("explicit authenticated export required");}return observed_common::Source(path,proof());}
ContactTerminalCandidateInput fixture(const observed_common::Source & s,const observed_common::Frame & f){
  const auto & m=f.coarse.front();const Eigen::Vector3d offset=m.q*Eigen::Vector3d(0,0,.202);TerminalNominalState x;
  x.position_com_ned_m=m.p+offset;x.velocity_com_ned_mps=m.v+m.w.cross(offset);x.orientation_body_frd_to_ned=m.q*Eigen::Quaterniond(0,1,0,0);
  TerminalNominalControl u{14.715,x.orientation_body_frd_to_ned.toRotationMatrix().transpose()*m.w};
  auto input=observed_common::forecast(f,s,x,u,TerminalNominalModel::synthetic_development_parameters(),1).forecast;
  input.request.fixed_terminal_time_s=f.origin_time+f.coarse.back().tau;input.terminal_interval_begin_s=*input.request.fixed_terminal_time_s;
  input.initial.execution.previous_thrust_error_n=.001;input.initial.execution.previous_rate_error_radps=.0001;
  input.extrapolate_reservation_increments=input.use_fixed_step_validated_refinement=input.use_fixed_step_nominal=true;return input;
}
std::ofstream fresh(const std::string & path){if(std::filesystem::exists(path)){throw std::runtime_error("refuse existing evidence");}std::ofstream f(path);f<<std::setprecision(17);return f;}
Eigen::Matrix<double,90,1> packed(const ContactUncertaintyInput & c){Eigen::Matrix<double,90,1> r;r<<TerminalNominalModel::pack_state(c.state),TerminalNominalModel::pack_control(c.control),TerminalNominalModel::pack_control(c.previous_control),TerminalNominalModel::pack_deck_node(c.deck),TerminalNominalModel::pack_parameters(c.parameters),c.uav.position_m,c.uav.velocity_mps,c.uav.orientation_rad,c.uav.angular_velocity_radps,c.deck_error.position_m,c.deck_error.velocity_mps,c.deck_error.orientation_rad,c.deck_error.angular_velocity_radps,c.thrust_error_n,c.previous_thrust_error_n,c.previous_rate_error_radps,c.time_error_s,c.uav_motion.speed_mps,c.uav_motion.acceleration_mps2,c.uav_motion.angular_speed_radps,c.uav_motion.angular_acceleration_radps2,c.deck_motion.speed_mps,c.deck_motion.acceleration_mps2,c.deck_motion.angular_speed_radps,c.deck_motion.angular_acceleration_radps2;return r;}
}
TEST(ControllerPrediction, FullOriginalCorpusAndCurrentAnchorConsumerArePreserved){
  const auto s=source();auto out=fresh("current_inputs.csv");out<<"scene,tick,purpose,status,payload";for(int k=0;k<90;++k){out<<",input_"<<k;}for(int k=0;k<39;++k){out<<",path_"<<k;}for(int k=0;k<42;++k){out<<",terminal_"<<k;}out<<'\n';
  int accepted=0,rejected=0,dense=0,origins=0;
  for(int scene=0;scene<5;++scene){for(const auto & f:s.episode(scene)){
    ++origins;TerminalNominalState x;TerminalNominalControl u{14.715,Eigen::Vector3d::Zero()};
    auto in=observed_common::forecast(f,s,x,u,TerminalNominalModel::synthetic_development_parameters(),1).forecast;
    if(f.raw_prediction_valid){in=fixture(s,f);}
    for(auto purpose:{Purpose::kOfflineSimulationJoint,Purpose::kOfflineObservedNominal}){
      ContactPredictionGuard g(f.epoch,ContactPredictionClock::kSynthetic,purpose,proof());const auto status=g.ingest(in.packet,f.origin_time);const auto prepared=g.prepare(in.initial);
      EXPECT_EQ(status==Status::kAccepted,f.continuous_accepted)<<f.episode<<'/'<<f.tick;
      EXPECT_EQ(bool(prepared.contact_input),f.continuous_accepted);EXPECT_EQ(prepared.purpose,purpose);EXPECT_FALSE(prepared.runtime_qualified);
      out<<scene<<','<<f.tick<<','<<int(purpose)<<','<<int(status)<<','<<bool(prepared.contact_input);
      if(prepared.contact_input){for(double v:packed(*prepared.contact_input)){out<<','<<v;}for(double v:prepared.margins.path_lower){out<<','<<v;}for(double v:prepared.margins.terminal_lower){out<<','<<v;}}
      else{for(int k=0;k<171;++k){out<<",nan";}}out<<'\n';
    }
    if(f.continuous_accepted){++accepted;dense+=f.dense.size();}else{++rejected;}
  }}
  EXPECT_EQ(origins,3005);EXPECT_EQ(accepted,1997);EXPECT_EQ(rejected,1008);EXPECT_EQ(dense,401397);
}
TEST(ControllerPrediction, ProofPurposeRoleAndRegisteredContractsStaySeparate){
  const auto s=source();const auto & frames=s.episode(0);const auto it=std::find_if(frames.begin(),frames.end(),[](const auto & f){return f.continuous_accepted;});ASSERT_NE(it,frames.end());auto in=fixture(s,*it);
  EXPECT_THROW(ContactPredictionGuard(it->epoch,ContactPredictionClock::kRos,Purpose::kOfflineSimulationJoint,proof()),std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(it->epoch,ContactPredictionClock::kSynthetic,Purpose::kRuntime,proof()),std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(it->epoch,ContactPredictionClock::kSynthetic,Purpose::kOfflineKnownSynthetic,proof()),std::invalid_argument);
  EXPECT_THROW(observed_common::Source(std::getenv("CONTACT_OBSERVED_EXPORT"),observed_common::kDerivedProofSha),std::runtime_error);
  ContactPredictionGuard original(it->epoch,ContactPredictionClock::kSynthetic,Purpose::kOfflineSimulationJoint,observed_common::kDerivedProofSha);EXPECT_NE(original.ingest(in.packet,it->origin_time),Status::kAccepted);
  auto zero=in.packet;for(auto & p:zero.points){p.error.position_ned_m=0.;}ContactPredictionGuard g(it->epoch,ContactPredictionClock::kSynthetic,Purpose::kOfflineObservedNominal,proof());EXPECT_NE(g.ingest(zero,it->origin_time),Status::kAccepted);
  auto bad=in.request;bad.trajectory.prediction_contract=TerminalSyntheticDeckTrajectory::kSimulationJointPredictionContract;in.request=bad;ContactTerminalCandidate nominal(it->epoch,Purpose::kOfflineObservedNominal,proof());EXPECT_EQ(nominal.evaluate(in).status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(nominal.diagnostics());
}
TEST(ControllerPrediction, ActualSourceReachesFullExclusionAndNominalBackend){
  const auto s=source();const auto & frames=s.episode(0);const auto it=std::find_if(frames.begin(),frames.end(),[](const auto & f){return f.continuous_accepted;});ASSERT_NE(it,frames.end());const auto in=fixture(s,*it);ContactWindowInput window;window.forecast=in;
  for(auto purpose:{Purpose::kOfflineSimulationJoint,Purpose::kOfflineObservedNominal}){
    const auto opportunities=generate_contact_opportunities(window,in.initial.now_s,purpose,proof());EXPECT_EQ(opportunities.status,Status::kAccepted);EXPECT_EQ(opportunities.times_s.size(),20U);
    ContactTerminalCandidate binder(it->epoch,purpose,proof());const auto result=binder.evaluate(in);const std::string stem=purpose==Purpose::kOfflineSimulationJoint?"full":"nominal";
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
    if(binder.diagnostics()){terminal_nmpc_replay::write_result_json(stem+"_result.json",*binder.diagnostics());}
    const ContactTerminalContext context{in.initial,*in.request.fixed_terminal_time_s,in.thrust_error_n,in.rate_error_radps,in.request.request_sequence};const auto * w=binder.view(context);if(w){terminal_nmpc_replay::write_result_json(stem+"_witness.json",w->solve);}
    auto f=fresh(stem+"_evaluation.json");f<<"{\"purpose\":"<<int(purpose)<<",\"status\":"<<int(result.status)<<",\"reason\":"<<std::quoted(result.reason)<<",\"elapsed_s\":"<<result.elapsed_s<<",\"has_witness\":"<<(w?"true":"false")<<",\"source_tick\":"<<it->tick<<",\"commands\":0,\"plant_advances\":0,\"real_H_s\":0}";
    if(purpose==Purpose::kOfflineSimulationJoint){EXPECT_EQ(result.status,ContactTerminalStatus::kUnreachable);EXPECT_EQ(result.reason,"ROBUST_GAP_NECESSARY_SET_EMPTY");EXPECT_FALSE(w);EXPECT_FALSE(binder.diagnostics());}
    else{ASSERT_TRUE(binder.diagnostics())<<result.reason;EXPECT_TRUE(binder.diagnostics()->solver_called);}
  }
}

TEST(ControllerPrediction, FiniteEstimatedContractDoesNotRelaxOriginalRequestBoundaries){
  const auto s=source();const auto & frames=s.episode(0);const auto it=std::find_if(frames.begin(),frames.end(),[](const auto & f){return f.continuous_accepted;});ASSERT_NE(it,frames.end());const auto in=fixture(s,*it);std::string reason;ASSERT_TRUE(TerminalNmpcSolver::validate_request(in.request,&reason))<<reason;
  for(int k=0;k<7;++k){auto r=in.request;
    if(k==0){r.trajectory.known_synthetic=true;}
    if(k==1){r.trajectory.prediction_contract+="x";}
    if(k==2){r.trajectory.prediction_contract="EXACT_SYNTHETIC_NODES";}
    if(k==3){r.trajectory.evaluation_time_s=std::nextafter(r.trajectory.source_time_s,INFINITY);}
    if(k==4){r.trajectory.nodes.pop_back();}
    if(k==5){r.trajectory.nodes.front().orientation_deck_up_to_ned.coeffs()[0]+=.01;}
    if(k==6){r.expected_epoch=0;}
    EXPECT_FALSE(TerminalNmpcSolver::validate_request(r,&reason))<<k;
  }
}
