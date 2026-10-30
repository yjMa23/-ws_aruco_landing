// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_normal_slew.hpp"
#include "window_adapter.hpp"
#include <iostream>

using namespace aruco_precision_landing_cpp;
namespace n=observed_normal_slew;
namespace s=observed_static_offline;

/** @brief 只读真实任务前缀及原receipt的连续绑定/投影探针；不求解、不采用、不推进plant。 */
int main(int argc,char ** argv)
{
  try{
    s::receipt_detail::need(argc==4,"usage: observed_normal_slew_probe CASE RECEIPT NEW_OUTPUT");
    const auto case_path=std::filesystem::canonical(argv[1]);const auto receipt_path=std::filesystem::canonical(argv[2]);
    std::ifstream input(receipt_path);n::Json receipt;input>>receipt;
    const auto tick=receipt.at("sequence").get<int>();n::Json frame;std::ifstream frames(case_path/"source_frames.jsonl");
    std::string line;while(std::getline(frames,line)){const auto row=n::Json::parse(line);if(row.at("tick")==tick){frame=row;break;}}
    s::receipt_detail::need(!frame.is_null()&&frame.at("request_model_time")==receipt.at("origin_s"),"ACTUAL_FRAME_BINDING");
    auto frame_directory=std::filesystem::path(frame.at("journal_directory").get<std::string>());
    if(frame_directory.is_relative()){frame_directory=case_path/frame_directory;}
    s::receipt_detail::need(std::filesystem::equivalent(receipt_path.parent_path(),frame_directory),"ACTUAL_RECEIPT_DIRECTORY");
    std::ifstream physical(case_path/"method_3_scene_0_contact_input.json");n::Json data;physical>>data;
    const auto model=TerminalNominalModel::synthetic_development_parameters();
    const auto p=TerminalNominalModel::pack_parameters(model);for(int j=0;j<33;++j){s::receipt_detail::need(p[j]==data.at("physical").at(j),"ORIGINAL_PHYSICAL_MODEL");}
    const auto packet=s::packet_from_receipt(receipt);s::receipt_detail::need(packet.epoch==data.at("epoch"),"ACTUAL_EPOCH");
    const auto packet_identity=s::receipt_detail::identity(packet);n::Json reference;
    for(const char * key:{"epoch","sequence","origin_s","observation_time_s","world_mean_pva","proof_prefix_sha256","artifact_sha256"}){reference[key]=receipt.at(key);}
    const n::ContinuousForecast source(receipt,packet,[packet_identity](const auto & candidate,std::string *){
      return s::receipt_detail::identity(candidate)==packet_identity;},[reference](const n::Json & candidate){
      return candidate==reference;});
    const auto a=frame.at("plant_state").get<std::array<double,10>>();TerminalNominalState state;
    state.position_com_ned_m={a[0],a[1],a[2]};state.velocity_com_ned_mps={a[3],a[4],a[5]};state.orientation_body_frd_to_ned={a[6],a[7],a[8],a[9]};
    const auto u=frame.at("actual_previous").get<std::array<double,4>>();const TerminalNominalControl previous{u[0],{u[1],u[2],u[3]}};
    const std::vector<double> holds{.03,.05,.05};const auto at=source.at(source.origin()+.13);int foot=0;double gap=INFINITY;
    for(int f=0;f<4;++f){const auto q=n::project_foot(state,model,holds,.13,at,f);if(q.gap_constant<gap){foot=f;gap=q.gap_constant;}}
    const auto q=n::assemble(state,model,previous,source.mean(),source.origin(),source.origin(),holds,foot);
    const auto vector=[](const auto & v){n::Json out=n::Json::array();for(int j=0;j<v.size();++j){out.push_back(v[j]);}return out;};
    const auto matrix=[&](const Eigen::MatrixXd & m){n::Json out=n::Json::array();for(int j=0;j<m.rows();++j){out.push_back(vector(m.row(j).transpose()));}return out;};
    n::Json report={{"scope","ACTUAL_PRECONTACT_SOURCE_BINDING_AND_PROJECTION_ONLY"},{"tick",tick},
      {"case",case_path.string()},{"receipt",receipt_path.string()},{"time",source.origin()},
      {"state",a},{"previous",u},{"physical",vector(p)},{"source_identity",source.identity()},
      {"problem",{{"P",matrix(q.P)},{"q",vector(q.q)},{"A",matrix(q.A)},{"lower",vector(q.lower)},
        {"upper",vector(q.upper)},{"holds",q.holds},{"preload",q.preload},{"selected_foot",q.selected_foot},
        {"gap_constants",q.gap_constants},{"minimum_feet",q.minimum_feet}}},
      {"source_nodes",packet.points.size()},{"current_velocity",vector(source.at(source.origin()).velocity)},
      {"current_omega_ned",vector(source.at(source.origin()).omega_ned)},{"control_solver_requests",0},
      {"plant_steps",0},{"source_gate_pass",false},{"offline_static_functional_pass",false},{"runtime_qualified",false}};
    s::receipt_detail::need(!std::filesystem::exists(argv[3]),"probe evidence already exists");
    std::ofstream output(argv[3]);output<<report.dump(2)<<'\n';output.close();
    std::cout<<n::Json{{"tick",tick},{"bound_nodes",packet.points.size()},{"rows",q.A.rows()},
      {"control_solver_requests",0},{"plant_steps",0},{"full_pass",false}}.dump()<<'\n';
  }catch(const std::exception & error){std::cerr<<error.what()<<'\n';return 1;}
}
