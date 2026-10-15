// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "contact_window_test_fixture.hpp"
#include "frozen_refinement.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
namespace aruco_precision_landing_cpp
{
namespace
{
/** @brief 重建原HEAVE请求，所有state/previous/序号取原字节；仅最后请求允许显式收紧策略。 */
ContactTerminalCandidateInput refinement_input(std::size_t k, bool fixed)
{
  const auto & row=frozen_refinement[k];TerminalNominalState x;TerminalNominalControl previous;
  x.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(row.x.data());
  x.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(row.x.data()+3);
  x.orientation_body_frd_to_ned={row.x[6],row.x[7],row.x[8],row.x[9]};
  previous={row.previous[0],Eigen::Map<const Eigen::Vector3d>(row.previous.data()+1)};
  auto in=window_test::input(TerminalOfflineScenarioId::kHeave,x,previous,row.cycle,1).forecast;
  in.request.request_sequence=row.sequence;in.request.fixed_terminal_time_s=1014.65;
  in.terminal_interval_begin_s=1014.65;
  in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1014.65;}),in.points.end());
  in.extrapolate_reservation_increments=true;in.use_fixed_step_validated_refinement=fixed;
  in.initial.execution.previous_thrust_error_n=.001;in.initial.execution.previous_rate_error_radps=.0001;
  return in;
}
ContactTerminalContext refinement_context(const ContactTerminalCandidateInput & in)
{return {in.initial,*in.request.fixed_terminal_time_s,in.thrust_error_n,in.rate_error_radps,in.request.request_sequence};}
/** @brief 原请求/actual诊断和实际witness分别导出，不赋予外部候选控制权限。 */
void save_refinement(const std::string & stem, ContactTerminalCandidate & binder,
  const ContactTerminalCandidateInput & in, const ContactTerminalEvaluation & result)
{
  terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;
  terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
  if(binder.diagnostics()){terminal_nmpc_replay::write_result_json(stem+"_result.json",*binder.diagnostics());}
  const auto * w=binder.view(refinement_context(in));
  if(w){terminal_nmpc_replay::write_result_json(stem+"_witness.json",w->solve);}
  ASSERT_FALSE(std::filesystem::exists(stem+"_evaluation.json"));
  std::ofstream f(stem+"_evaluation.json");f.exceptions(std::ios::failbit|std::ios::badbit);f<<std::setprecision(17);
  f<<"{\"status\":"<<int(result.status)<<",\"reason\":"<<std::quoted(result.reason)<<",\"elapsed_s\":"<<result.elapsed_s
    <<",\"witness\":"<<(w?"true":"false")<<",\"direct_plant_advances\":0}";
}
TEST(ContactValidatedRefinement, OriginalN8MeritFailureRemains)
{
  ContactTerminalCandidate binder(window_test::synthetic_epoch());
  for(std::size_t k=0;k<frozen_refinement.size();++k){
    auto in=refinement_input(k,false);const auto before=in.request.x0;const auto result=binder.evaluate(in);
    EXPECT_EQ(TerminalNominalModel::pack_state(before),TerminalNominalModel::pack_state(in.request.x0));
    save_refinement("merit_"+std::to_string(in.request.request_sequence),binder,in,result);
    if(k+1<frozen_refinement.size()){ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;}
    else {EXPECT_EQ(result.status,ContactTerminalStatus::kSolverRejected);ASSERT_TRUE(binder.diagnostics());
      EXPECT_EQ(binder.diagnostics()->raw_backend_status,2);EXPECT_FALSE(binder.diagnostics()->candidate);
      EXPECT_FALSE(binder.view(refinement_context(in)));}
  }
}
TEST(ContactValidatedRefinement, SameFrozenN8FixedStepMustActuallyPass)
{
  ContactTerminalCandidate binder(window_test::synthetic_epoch());
  for(std::size_t k=0;k<frozen_refinement.size();++k){
    auto in=refinement_input(k,k+1==frozen_refinement.size());const auto before=in.request.x0;
    const auto result=binder.evaluate(in);save_refinement("fixed_"+std::to_string(in.request.request_sequence),binder,in,result);
    EXPECT_EQ(TerminalNominalModel::pack_state(before),TerminalNominalModel::pack_state(in.request.x0));
    ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;
    ASSERT_TRUE(binder.diagnostics());EXPECT_EQ(binder.diagnostics()->raw_backend_status,0);
    if(k+1==frozen_refinement.size()){
      EXPECT_LE(result.elapsed_s,.05);const auto * w=binder.view(refinement_context(in));ASSERT_TRUE(w);ASSERT_TRUE(w->solve.candidate);
      EXPECT_EQ(w->solve.candidate->active_steps,8);EXPECT_LE(w->solve.kkt_residual_max,1e-7);
      EXPECT_GT(w->rollout.coverage.path_lower.minCoeff(),0);EXPECT_GT(w->rollout.coverage.terminal_lower.minCoeff(),0);
      EXPECT_EQ(w->solve.attempts.back().initialization,"FIXED_STEP_SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL");
    }
  }
}
TEST(ContactValidatedRefinement, UnreservedFlagRejectedBeforeSolve)
{
  ContactTerminalCandidate binder(window_test::synthetic_epoch());auto in=refinement_input(0,true);
  in.reserve_constraint_margins=false;in.extrapolate_reservation_increments=false;
  const auto result=binder.evaluate(in);save_refinement("unreserved",binder,in,result);
  EXPECT_EQ(result.status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(binder.diagnostics());
  EXPECT_FALSE(binder.view(refinement_context(in)));
}
TEST(ContactValidatedRefinement, FailureAndResetNeverRetainRejectedPrimal)
{
  ContactTerminalCandidate binder(window_test::synthetic_epoch());auto in=refinement_input(12,true);
  const auto fresh=binder.evaluate(in);save_refinement("fresh",binder,in,fresh);
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);
  EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"RESET_COLD");
  auto invalid=in;invalid.request.request_sequence+=1;invalid.request.x0.orientation_body_frd_to_ned={0,0,0,0};
  const auto rejected=binder.evaluate(invalid);EXPECT_EQ(rejected.status,ContactTerminalStatus::kInvalidInput);
  EXPECT_FALSE(binder.diagnostics());EXPECT_FALSE(binder.view(refinement_context(invalid)));
  in.request.request_sequence+=2;const auto after=binder.evaluate(in);save_refinement("after_failure",binder,in,after);
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);
  EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"RESET_COLD");
  binder.reset(window_test::synthetic_epoch());auto reset=refinement_input(12,true);reset.initial.expected_generation=2;
  const auto result=binder.evaluate(reset);save_refinement("reset",binder,reset,result);
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);
  EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"RESET_COLD");
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
