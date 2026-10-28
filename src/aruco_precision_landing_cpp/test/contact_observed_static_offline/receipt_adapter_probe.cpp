// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "window_adapter.hpp"
#include "../contact_general_window_offline/general_opportunity_input.hpp"
#include <iostream>
using namespace aruco_precision_landing_cpp;
namespace s=observed_static_offline;

/** @brief 仅对已完成真实任务的已验receipt核转录/guard；不求解、不采用控制或推进plant。 */
int main(int argc,char ** argv)
{
  try {
    if(argc!=4) {throw std::invalid_argument("usage: receipt_adapter_probe CASE RECEIPT NEW_OUTPUT");}
    const auto case_path=std::filesystem::path(argv[1]);std::ifstream source(argv[2]);
    s::Json receipt;source>>receipt;
    std::ifstream frames(case_path/"source_frames.jsonl");std::string line;s::Json frame;
    while(std::getline(frames,line)) {frame=s::Json::parse(line);}
    const auto values=frame.at("plant_state").get<std::array<double,10>>();
    TerminalNominalState x;x.position_com_ned_m={values[0],values[1],values[2]};
    x.velocity_com_ned_mps={values[3],values[4],values[5]};
    x.orientation_body_frd_to_ned={values[6],values[7],values[8],values[9]};
    const auto control=frame.at("actual_previous").get<std::array<double,4>>();
    const TerminalNominalControl previous{control[0],{control[1],control[2],control[3]}};
    const auto packet=s::packet_from_receipt(receipt);
    const auto expected=s::receipt_detail::identity(packet);
    const ContactOfflinePredictionValidator validator=[expected](const auto & candidate,std::string * reason) {
      const bool valid=s::receipt_detail::identity(candidate)==expected;
      if(!valid&&reason) {*reason="actual saved source receipt differs from packet";}
      return valid;
    };
    ContactPredictionGuard guard(packet.epoch,ContactPredictionClock::kSynthetic,
      ContactPredictionPurpose::kOfflineObservedBounded,{},validator);
    auto input=s::forecast(frame,receipt,x,previous,TerminalNominalModel::synthetic_development_parameters(),
      guard.generation());
    std::string reason;
    s::receipt_detail::need(TerminalSyntheticDeckTrajectory::validate(input.forecast.request.trajectory,
      packet.epoch,&reason),reason.c_str());
    s::receipt_detail::need(TerminalNmpcSolver::validate_request(input.forecast.request,&reason),reason.c_str());
    const auto status=guard.ingest(packet,packet.origin_time_s,&reason);
    s::receipt_detail::need(status==ContactPredictionStatus::kAccepted,reason.c_str());
    const auto margins=guard.prepare(input.forecast.initial);
    s::receipt_detail::need(margins.status==ContactPredictionStatus::kAccepted,margins.reason.c_str());
    s::receipt_detail::need(!margins.runtime_qualified&&!margins.statistical_prediction_set_used,"unexpected qualification");
    const auto opportunities=generate_contact_opportunities(input,packet.origin_time_s,
      ContactPredictionPurpose::kOfflineObservedBounded,{},validator);
    s::receipt_detail::need(opportunities.status==ContactPredictionStatus::kAccepted,opportunities.reason.c_str());
    auto changed=packet;changed.sequence++;changed.points[0].error.position_ned_m+=1e-12;
    s::receipt_detail::need(guard.ingest(changed,packet.origin_time_s)==ContactPredictionStatus::kScopeNotQualified,
      "modified packet borrowed original receipt");
    s::Json result={{"actual_saved_receipt_transcription_pass",true},{"origin",packet.origin_time_s},
      {"epoch",packet.epoch},{"observation_sequence",frame.at("tick")},{"packet_sequence",packet.sequence},
      {"points",packet.points.size()},{"coarse_nodes",input.forecast.request.trajectory.nodes.size()},
      {"opportunities",opportunities.times_s},{"current_margin_valid",margins.margins.valid},
      {"current_margin_feasible",margins.margins.feasible},{"source_gate_pass",false},{"qualified_adoption",false},
      {"runtime_qualified",false},{"full_offline_goal_pass",false},{"control_solver_requests",0},{"plant_steps",0}};
    s::receipt_detail::need(!std::filesystem::exists(argv[3]),"probe evidence exists");
    std::ofstream output(argv[3]);output<<result.dump(2)<<'\n';output.close();
    std::cout<<result.dump()<<std::endl;
  } catch(const std::exception & error) {std::cerr<<error.what()<<std::endl;return 1;}
}
