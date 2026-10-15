// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 复用原协议；该target只选择新矩阵，原注册tests另在依赖回归运行。
#include "../contact_recovery_offline/contact_recovery_handover_test.cpp"
#include "aruco_precision_landing_cpp/contact_candidate_reservation.hpp"
#include "translation_failure.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
class ContactRecoveryScenes : public testing::TestWithParam<int>
{
protected:
  void SetUp() override
  {
    root_=std::filesystem::current_path();const auto path=root_/std::to_string(GetParam());
    ASSERT_FALSE(std::filesystem::exists(path));ASSERT_TRUE(std::filesystem::create_directory(path));
    std::filesystem::current_path(path);
  }
  void TearDown() override {std::filesystem::current_path(root_);}
  std::filesystem::path root_;
};
TEST_P(ContactRecoveryScenes, CompleteOriginalBudgetRecoveryAndFixedT)
{
  continuous_recovery(static_cast<TerminalOfflineScenarioId>(GetParam()),true);
}
INSTANTIATE_TEST_SUITE_P(FiveOriginalScenes,ContactRecoveryScenes,testing::Range(0,5));
TEST(ContactRecoveryScenesReserve, ObservedIncrementKeepsFirstStepAndTightensLargerUncertainty)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);
  auto in=input(kScene,c.initial_state,c.initial_previous_control,0,1).forecast;
  in.request.fixed_terminal_time_s=1001;in.terminal_interval_begin_s=1001;
  TerminalNmpcSolver solver;const auto solved=solver.solve(in.request);ASSERT_TRUE(solved.candidate);
  ContactPredictionGuard guard(in.request.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(guard.ingest(in.packet,1000),ContactPredictionStatus::kAccepted);
  ContactCandidateRolloutRequest roll;roll.initial=in.initial;roll.points=in.points;roll.terminal_interval_begin_s=1001;
  for(int k=0;k<20;++k){roll.holds.push_back({1000+in.request.trajectory.node_times_s[k+1],solved.candidate->u[k],in.thrust_error_n,in.rate_error_radps});}
  const auto covered=ContactCandidateRollout::build(guard,roll);ASSERT_TRUE(covered.coverage.valid);
  TerminalConstraintLowerBounds zero;
  const auto first=ContactCandidateReservation::advance(in.request,*solved.candidate,covered,zero);
  const auto same=ContactCandidateReservation::advance(in.request,*solved.candidate,covered,zero,true);
  ASSERT_TRUE(first);ASSERT_TRUE(same);EXPECT_EQ(first->path,same->path);EXPECT_EQ(first->terminal,same->terminal);
  for(auto & p:in.packet.points){p.error={.0002,.0002,.0002,.0002};}
  roll.initial.execution.uav={.0002,.0002,.0002,.0002};for(auto & h:roll.holds){h.thrust_error_n*=2;h.rate_error_radps*=2;}
  ContactPredictionGuard larger(in.request.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(larger.ingest(in.packet,1000),ContactPredictionStatus::kAccepted);
  const auto large=ContactCandidateRollout::build(larger,roll);ASSERT_TRUE(large.coverage.valid);
  const auto next=ContactCandidateReservation::advance(in.request,*solved.candidate,large,*first,true);ASSERT_TRUE(next);
  for(int k=0;k<20;++k){for(int j=0;j<39;++j){EXPECT_GE(next->path[k][j],first->path[k][j]);}}
  for(int j=0;j<42;++j){EXPECT_GE(next->terminal[j],first->terminal[j]);}
  auto bad=*first;bad.terminal[0]=NAN;EXPECT_FALSE(ContactCandidateReservation::advance(in.request,*solved.candidate,large,bad,true));
  in.extrapolate_reservation_increments=true;in.reserve_constraint_margins=false;
  ContactTerminalCandidate binder(in.request.expected_epoch);EXPECT_EQ(binder.evaluate(in).status,ContactTerminalStatus::kInvalidInput);
  EXPECT_FALSE(binder.diagnostics());
  terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;terminal_nmpc_replay::write_snapshot_json("increment_request.json",snapshot);
  terminal_nmpc_replay::write_result_json("increment_result.json",solved);
  auto out=fresh("increment_formula.json");out<<"{\"first_cells\":[";
  for(std::size_t k=0;k<covered.coverage.cells.size();++k){if(k){out<<',';}array(out,covered.coverage.cells[k].path_lower);}
  out<<"],\"large_cells\":[";for(std::size_t k=0;k<large.coverage.cells.size();++k){if(k){out<<',';}array(out,large.coverage.cells[k].path_lower);}
  out<<"],\"first_terminal\":";array(out,covered.coverage.terminal_lower);out<<",\"large_terminal\":";array(out,large.coverage.terminal_lower);
  out<<",\"path\":[";for(int k=0;k<20;++k){if(k){out<<',';}array(out,next->path[k]);}
  out<<"],\"terminal\":";array(out,next->terminal);out<<"}\n";
}
TEST(ContactRecoveryScenesReserve, OriginalTranslationFailedRequestAndSourceUnchanged)
{
  TerminalNominalState x;x.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(translation_x.data());
  x.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(translation_x.data()+3);
  x.orientation_body_frd_to_ned=Eigen::Quaterniond(translation_x[6],translation_x[7],translation_x[8],translation_x[9]);
  TerminalNominalControl previous{translation_u[0],Eigen::Map<const Eigen::Vector3d>(translation_u.data()+1)};
  ContactWindowInput wire=input(TerminalOfflineScenarioId::kTranslation,x,previous,19,2);
  auto & in=wire.forecast;in.request.fixed_terminal_time_s=1001.95;in.request.request_sequence=translation_sequence;
  in.terminal_interval_begin_s=1001.95;in.extrapolate_reservation_increments=true;
  in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1001.95;}),in.points.end());
  ContactTerminalCandidate binder(in.request.expected_epoch);binder.reset(in.request.expected_epoch);
  const auto result=binder.evaluate(in);ContactWindowEvaluation saved;ContactWindowAttempt attempt;
  attempt.request_sequence=translation_sequence;attempt.terminal_time_s=1001.95;attempt.evaluation=result;attempt.diagnostics=binder.diagnostics();
  const auto * witness=binder.view({in.initial,1001.95,in.thrust_error_n,in.rate_error_radps,translation_sequence});
  if(witness){saved.evidence=*witness;}saved.attempts.push_back(attempt);save_tick("translation_original_19",wire,saved);
  ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;ASSERT_NE(witness,nullptr);
  EXPECT_TRUE(witness->rollout.coverage.path_feasible);EXPECT_TRUE(witness->rollout.coverage.terminal_feasible);
}
TEST(ContactRecoveryScenesNegative, OriginalInfeasibleThenHardGeometryAndRecoveryTimeoutNoPlant)
{
  const auto scene=TerminalOfflineScenarioId::kInfeasible;
  const auto c=TerminalNmpcClosedLoop::reference_scenario(scene);Harness f;
  auto out=fresh("infeasible.jsonl");
  for(int k=0;k<2;++k){const double now=1000+.05*k;f.refresh(now,true);f.freeze(c.initial_previous_control,now);
    auto in=input(scene,c.initial_state,c.initial_previous_control,k,f.task.generation());
    const auto r=f.tick(in);ASSERT_FALSE(r.command);ASSERT_FALSE(r.evidence);ASSERT_FALSE(f.owner.terminal_output_eligible());
    out<<"{\"cycle\":"<<k<<",\"time\":"<<now<<",\"state\":"<<static_cast<int>(r.state)
      <<",\"reason\":"<<std::quoted(r.reason)<<",\"commands\":0,\"plant_advances\":0,\"complete_wall_s\":"<<f.complete_wall_s
      <<",\"x\":";array(out,TerminalNominalModel::pack_state(c.initial_state));out<<",\"attempts\":[";
    for(std::size_t j=0;j<r.attempts.size();++j){if(j){out<<',';}out<<static_cast<int>(r.attempts[j].evaluation.status);}
    out<<"]}\n";
    EXPECT_EQ(r.state,k==0?State::WAIT:State::RECOVER);
    save_tick("infeasible_"+std::to_string(k),in,r);
  }
  auto in=input(scene,c.initial_state,c.initial_previous_control,1,f.task.generation());
  const auto r=f.task.evaluate(in,f.owner,f.at(1000.86));EXPECT_EQ(r.state,State::ABORT);
  EXPECT_FALSE(r.command);EXPECT_FALSE(r.evidence);
  out<<"{\"cycle\":2,\"time\":1000.86,\"state\":"<<static_cast<int>(r.state)
    <<",\"commands\":0,\"plant_advances\":0,\"attempts\":[]}\n";
}
}
}
