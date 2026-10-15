// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "terminal_nmpc_snapshot.hpp"
#include "frozen_ablation_nominal_step.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <gtest/gtest.h>
namespace aruco_precision_landing_cpp
{
/** @brief 同原目标及真实前序请求重建history，只有目标显式全步；无外部primal或plant。 */
TEST(TerminalAblationNominalStep, FrozenTargetsAndActualMeritPrefixes)
{
  ASSERT_FALSE(std::filesystem::exists("actual_history.jsonl"));
  std::ofstream audit("actual_history.jsonl");audit.exceptions(std::ios::failbit|std::ios::badbit);audit<<std::setprecision(17);
  for(bool fixed:{false,true}){
    std::unique_ptr<TerminalNmpcSolver> solver;int group=-1;
    for(const auto & row:frozen_ablation_nominal_step){
      if(group!=row.group){solver=std::make_unique<TerminalNmpcSolver>();group=row.group;}
      const auto config=TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(row.scene));
      TerminalNominalState state;state.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(row.x.data());
      state.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(row.x.data()+3);
      state.orientation_body_frd_to_ned={row.x[6],row.x[7],row.x[8],row.x[9]};
      TerminalNominalControl previous{row.previous[0],Eigen::Map<const Eigen::Vector3d>(row.previous.data()+1)};
      auto request=terminal_nmpc_replay::make_request(config,state,previous,row.cycle);request.fixed_terminal_time_s=1001;
      const auto start=std::chrono::steady_clock::now();
      const auto result=fixed&&row.target?solver->solve(request,true):solver->diagnose_once(request,
        row.cycle==0?TerminalDiagnosticInitialization::kResetCold:TerminalDiagnosticInitialization::kExistingWarm);
      const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
      audit<<"{\"fixed_arm\":"<<(fixed?"true":"false")<<",\"group\":"<<row.group<<",\"cycle\":"<<row.cycle
        <<",\"target\":"<<(row.target?"true":"false")<<",\"raw\":"<<result.raw_backend_status.value_or(-1)
        <<",\"semantic\":"<<std::quoted(TerminalNmpcSolver::status_string(result.semantic_status))
        <<",\"candidate\":"<<(result.candidate?"true":"false")<<",\"KKT\":"<<result.kkt_residual_max<<",\"wall_s\":"<<wall<<"}\n";
      const std::string stem=std::string(fixed?"fixed_":"merit_")+std::to_string(row.group)+"_"+std::to_string(row.cycle);
      terminal_nmpc_replay::Snapshot snapshot;snapshot.request=request;snapshot.initialization_available=!result.attempts.empty();
      if(!result.attempts.empty()){snapshot.initialization=result.attempts.front().initial;}
      terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
      if(row.target){
        terminal_nmpc_replay::write_result_json(stem+"_result.json",result);
        ASSERT_FALSE(std::filesystem::exists(stem+"_wall.json"));
        std::ofstream out(stem+"_wall.json");out.exceptions(std::ios::failbit|std::ios::badbit);out<<std::setprecision(17);
        out<<"{\"wall_s\":"<<wall<<",\"direct_plant_advances\":0}";
        if(fixed){EXPECT_EQ(result.raw_backend_status,0)<<row.group<<" "<<result.failure_reason;EXPECT_LE(wall,.05);
          EXPECT_TRUE(result.semantic_status==TerminalSolveStatus::kValidatedCandidate||result.semantic_status==TerminalSolveStatus::kRejectedCandidate);
          EXPECT_LE(result.kkt_residual_max,1e-7);ASSERT_FALSE(result.attempts.empty());
          EXPECT_EQ(result.attempts.front().initialization.find("FIXED_STEP_NOMINAL_"),0U);}
        else{EXPECT_EQ(result.raw_backend_status,row.raw);}
      }else{ASSERT_EQ(result.raw_backend_status,0)<<row.group<<" "<<row.cycle<<" "<<result.failure_reason;ASSERT_TRUE(result.candidate);}
    }
  }
}
}  // namespace aruco_precision_landing_cpp
