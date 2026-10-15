// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "../contact_observed_common_offline/observed_common_adapter.hpp"
#include "terminal_nmpc_snapshot.hpp"
using namespace aruco_precision_landing_cpp;
TEST(ObservedForecastBinding, ActualFirstAcceptedSourceReachesItsDeclaredConsumer)
{
  const char * path=std::getenv("CONTACT_OBSERVED_EXPORT");ASSERT_NE(path,nullptr);
  const observed_common::Source source(path,observed_common::kDerivedProofSha);
  const auto & frames=source.episode(0);
  const auto found=std::find_if(frames.begin(),frames.end(),[](const auto & f){return f.continuous_accepted;});
  ASSERT_NE(found,frames.end());const auto & frame=*found;
  const auto parameters=TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state;state.position_com_ned_m=frame.coarse.front().p+Eigen::Vector3d(0,0,-.202);
  state.velocity_com_ned_mps=frame.coarse.front().v;TerminalNominalControl hover{14.715,Eigen::Vector3d::Zero()};
  const auto window=observed_common::forecast(frame,source,state,hover,parameters,1);
  auto input=window.forecast;input.request.fixed_terminal_time_s=window.terminal_times_s.back();
  input.terminal_interval_begin_s=*input.request.fixed_terminal_time_s;
  input.initial.execution.previous_thrust_error_n=.001;input.initial.execution.previous_rate_error_radps=.0001;
  input.extrapolate_reservation_increments=input.use_fixed_step_validated_refinement=input.use_fixed_step_nominal=true;
  ASSERT_FALSE(std::filesystem::exists("source_points.csv"));
  std::ofstream source_out("source_points.csv");source_out<<std::setprecision(17)<<"index,tau_s,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz,position_m,velocity_mps,orientation_rad,angular_velocity_radps\n";
  for(std::size_t k=0;k<input.packet.points.size();++k){const auto & point=input.packet.points[k];const auto & m=point.mean;Eigen::Matrix<double,24,1> row;
    row<<m.relative_time_s,m.position_ned_m,m.velocity_ned_mps,m.acceleration_ned_mps2,m.orientation_deck_to_ned.w(),m.orientation_deck_to_ned.x(),m.orientation_deck_to_ned.y(),m.orientation_deck_to_ned.z(),m.angular_velocity_ned_radps,m.angular_acceleration_ned_radps2,point.error.position_ned_m,point.error.velocity_ned_mps,point.error.orientation_rad,point.error.angular_velocity_ned_radps;
    source_out<<k;for(double value:row){source_out<<','<<value;}source_out<<'\n';}
  for(auto purpose:{ContactPredictionPurpose::kOfflineSimulationJoint,ContactPredictionPurpose::kOfflineObservedNominal}){
    const std::string stem=purpose==ContactPredictionPurpose::kOfflineObservedNominal?"nominal":"full";
    ASSERT_FALSE(std::filesystem::exists(stem+"_evaluation.json"));
    ContactTerminalCandidate binder(frame.epoch,purpose,observed_common::kDerivedProofSha);
    const auto result=binder.evaluate(input);
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=input.request;
    terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
    if(binder.diagnostics()){terminal_nmpc_replay::write_result_json(stem+"_result.json",*binder.diagnostics());}
    const ContactTerminalContext context{input.initial,*input.request.fixed_terminal_time_s,input.thrust_error_n,input.rate_error_radps,input.request.request_sequence};
    const auto * witness=binder.view(context);
    std::ofstream out(stem+"_evaluation.json");out<<std::setprecision(17)<<"{\"status\":"<<int(result.status)<<",\"reason\":"<<std::quoted(result.reason)
      <<",\"elapsed_s\":"<<result.elapsed_s<<",\"packet_artifact_id\":"<<std::quoted(input.packet.artifact_id)
      <<",\"trajectory_provenance\":"<<std::quoted(input.request.trajectory.provenance)<<",\"has_witness\":"<<(witness?"true":"false")
      <<",\"source_points\":"<<input.packet.points.size()<<",\"commands\":0,\"plant_advances\":0,\"real_H_s\":0}";
    if(witness){terminal_nmpc_replay::write_result_json(stem+"_witness.json",witness->solve);}
    if(purpose==ContactPredictionPurpose::kOfflineSimulationJoint){EXPECT_EQ(result.status,ContactTerminalStatus::kUnreachable)<<result.reason;EXPECT_EQ(result.reason,"ROBUST_GAP_NECESSARY_SET_EMPTY");}
    else{ASSERT_TRUE(binder.diagnostics())<<result.reason;EXPECT_TRUE(binder.diagnostics()->solver_called);}
  }
}
