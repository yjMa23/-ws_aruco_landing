// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "contact_window_test_fixture.hpp"
#include "frozen_nominal_step.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
namespace aruco_precision_landing_cpp
{
namespace
{
/** @brief 从封存反馈重建原输入，只在目标请求切换nominal策略；不消费外部candidate。 */
ContactTerminalCandidateInput nominal_input(const FrozenNominalStep & row, bool fixed)
{
  TerminalNominalState x;TerminalNominalControl previous;
  x.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(row.x.data());
  x.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(row.x.data()+3);
  x.orientation_body_frd_to_ned={row.x[6],row.x[7],row.x[8],row.x[9]};
  previous={row.previous[0],Eigen::Map<const Eigen::Vector3d>(row.previous.data()+1)};
  auto in=window_test::input(static_cast<TerminalOfflineScenarioId>(row.scene),x,previous,row.tick,1,row.method==4?0:1).forecast;
  in.request.request_sequence=row.sequence;in.request.fixed_terminal_time_s=1014.65;
  in.request.variant=static_cast<TerminalNmpcVariant>(row.variant);in.terminal_interval_begin_s=1014.65;
  in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1014.65;}),in.points.end());
  in.extrapolate_reservation_increments=true;in.use_fixed_step_validated_refinement=true;
  in.use_fixed_step_nominal=fixed;
  in.initial.execution.previous_thrust_error_n=row.method==4?0:.001;
  in.initial.execution.previous_rate_error_radps=row.method==4?0:.0001;
  return in;
}
ContactTerminalContext context(const ContactTerminalCandidateInput & in)
{return {in.initial,*in.request.fixed_terminal_time_s,in.thrust_error_n,in.rate_error_radps,in.request.request_sequence};}
void save(const std::string & stem,ContactTerminalCandidate & binder,
  const ContactTerminalCandidateInput & in,const ContactTerminalEvaluation & result,bool target)
{
  terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;
  terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
  if(binder.diagnostics()){terminal_nmpc_replay::write_result_json(stem+"_result.json",*binder.diagnostics());}
  const auto * w=binder.view(context(in));
  if(w){terminal_nmpc_replay::write_result_json(stem+"_witness.json",w->solve);}
  ASSERT_FALSE(std::filesystem::exists(stem+"_evaluation.json"));
  std::ofstream f(stem+"_evaluation.json");f.exceptions(std::ios::failbit|std::ios::badbit);f<<std::setprecision(17);
  f<<"{\"status\":"<<int(result.status)<<",\"reason\":"<<std::quoted(result.reason)<<",\"elapsed_s\":"<<result.elapsed_s
    <<",\"witness\":"<<(w?"true":"false")<<",\"direct_plant_advances\":0";
  if(w){f<<",\"coverage_path_min\":"<<w->rollout.coverage.path_lower.minCoeff()
      <<",\"coverage_terminal_min\":"<<w->rollout.coverage.terminal_lower.minCoeff();}
  f<<'}';
  if(w&&target){
    ASSERT_FALSE(std::filesystem::exists(stem+"_rollout.txt"));
    std::ofstream out(stem+"_rollout.txt");out.exceptions(std::ios::failbit|std::ios::badbit);out<<std::setprecision(17);
    const auto & r=w->rollout.coverage;
    out<<int(r.status)<<' '<<r.valid<<' '<<r.path_feasible<<' '<<r.terminal_feasible
      <<' '<<r.runtime_qualified<<' '<<r.formal_roundoff_qualified<<' '<<r.cells.size();
    for(double v:r.path_lower){out<<' '<<v;}for(double v:r.terminal_lower){out<<' '<<v;}
    for(std::size_t k=0;k<r.cells.size();++k){const auto & c=r.cells[k];
      for(double v:c.path_lower){out<<' '<<v;}for(double v:c.curvature_mps2){out<<' '<<v;}
      out<<' '<<c.enclosing_duration_s;for(double v:c.mean_closure_errors){out<<' '<<v;}
      const auto & right=w->rollout.plan->cells[k].right.execution;
      for(double v:TerminalNominalModel::pack_state(right.state)){out<<' '<<v;}
      out<<' '<<right.uav.position_m<<' '<<right.uav.velocity_mps<<' '
        <<right.uav.orientation_rad<<' '<<right.uav.angular_velocity_radps;
    }out<<'\n';
  }
}
TEST(ContactNominalStep, OriginalInputsAndActualHistories)
{
  for(bool fixed:{false,true}){
    std::unique_ptr<ContactTerminalCandidate> binder;int group=-1;
    for(const auto & row:frozen_nominal_step){
      if(row.group!=group){binder=std::make_unique<ContactTerminalCandidate>(window_test::synthetic_epoch());group=row.group;}
      auto in=nominal_input(row,fixed&&row.target);const auto result=binder->evaluate(in);
      save(std::string(fixed?"fixed_":"merit_")+std::to_string(row.group)+"_"+std::to_string(row.tick),*binder,in,result,row.target);
      ASSERT_TRUE(binder->diagnostics());
      if(row.target&&fixed){
        EXPECT_EQ(binder->diagnostics()->raw_backend_status,0)<<row.group<<" "<<result.reason;
        EXPECT_EQ(binder->diagnostics()->semantic_status,TerminalSolveStatus::kValidatedCandidate);
        EXPECT_LE(binder->diagnostics()->kkt_residual_max,1e-7);EXPECT_LE(result.elapsed_s,.05);
        EXPECT_EQ(binder->diagnostics()->attempts.front().initialization.find("FIXED_STEP_NOMINAL_"),0U);
        if(row.method==4){EXPECT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;}
      }else{EXPECT_EQ(binder->diagnostics()->raw_backend_status,row.raw);}
    }
  }
}
TEST(ContactNominalStep, InvalidResetAndDefaultNeverKeepStrategyOrRejectedPrimal)
{
  const auto in=nominal_input(frozen_nominal_step.front(),false);TerminalNmpcSolver solver;
  EXPECT_EQ(solver.solve(in.request,true).raw_backend_status,0);
  auto invalid=in.request;invalid.x0.orientation_body_frd_to_ned={0,0,0,0};
  const auto failed=solver.solve(invalid,true);EXPECT_FALSE(failed.solver_called);EXPECT_FALSE(failed.candidate);
  const auto after=solver.solve(in.request);ASSERT_FALSE(after.attempts.empty());
  EXPECT_EQ(after.attempts.front().initialization,"RESET_COLD");EXPECT_FALSE(after.warm_start_accepted);
  terminal_nmpc_replay::write_result_json("default_after_failure.json",after);
  solver.reset();const auto reset=solver.solve(in.request);ASSERT_FALSE(reset.attempts.empty());
  EXPECT_EQ(reset.attempts.front().initialization,"RESET_COLD");EXPECT_FALSE(reset.warm_start_accepted);
  terminal_nmpc_replay::write_result_json("default_after_reset.json",reset);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
