// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 直接复用原连续恢复验收用例，保留其输入、门、命令采用及失败零推进检查。
#include "../contact_recovery_offline/contact_recovery_handover_test.cpp"
#include "aruco_precision_landing_cpp/contact_candidate_reservation.hpp"
#include "frozen_requests.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
class FrozenReservation : public testing::TestWithParam<int> {};
TEST_P(FrozenReservation, OriginalRequestAndSourcePassUnchangedCoverage)
{
  const auto & record = frozen_requests[GetParam()];
  TerminalNominalState x; x.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(record.x.data());
  x.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(record.x.data()+3);
  x.orientation_body_frd_to_ned=Eigen::Quaterniond(record.x[6],record.x[7],record.x[8],record.x[9]);
  TerminalNominalControl previous{record.u[0],Eigen::Map<const Eigen::Vector3d>(record.u.data()+1)};
  auto in=window_test::input(kScene,x,previous,record.cycle,2).forecast;
  in.request.fixed_terminal_time_s=1001.95;in.request.request_sequence=record.sequence;
  in.terminal_interval_begin_s=1001.95;
  in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1001.95;}),in.points.end());
  auto frozen=in;frozen.reserve_constraint_margins=false;
  ContactTerminalCandidate original(in.request.expected_epoch);original.reset(in.request.expected_epoch);
  EXPECT_EQ(original.evaluate(frozen).status,ContactTerminalStatus::kCoverageRejected);
  ASSERT_TRUE(original.diagnostics());EXPECT_FALSE(original.diagnostics()->candidate);
  ContactTerminalCandidate planner(in.request.expected_epoch);planner.reset(in.request.expected_epoch);
  ASSERT_EQ(planner.generation(),2U);
  const auto result=planner.evaluate(in);
  ContactTerminalContext context{in.initial,1001.95,in.thrust_error_n,in.rate_error_radps,record.sequence};
  const auto * witness=planner.view(context);
  ContactWindowInput wire;wire.forecast=in;ContactWindowEvaluation saved;
  ContactWindowAttempt attempt;attempt.request_sequence=record.sequence;attempt.terminal_time_s=1001.95;
  attempt.evaluation=result;attempt.diagnostics=planner.diagnostics();saved.attempts.push_back(attempt);
  if(witness){saved.evidence=*witness;}
  save_tick("frozen_"+std::to_string(record.cycle),wire,saved);
  ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;ASSERT_NE(witness,nullptr);
  EXPECT_TRUE(witness->rollout.coverage.path_feasible);EXPECT_TRUE(witness->rollout.coverage.terminal_feasible);
  EXPECT_FALSE(planner.diagnostics()->candidate);EXPECT_LE(result.elapsed_s,1);
  double backend=0;for(const auto & a:witness->solve.attempts){backend+=a.elapsed_s;}
  EXPECT_DOUBLE_EQ(witness->solve.backend_elapsed_s,backend);
  EXPECT_GE(witness->solve.elapsed_s,backend);EXPECT_LE(witness->solve.elapsed_s,result.elapsed_s);
  auto out=fresh("frozen_"+std::to_string(record.cycle)+"_coverage.json");
  out<<"{\"path\":";array(out,witness->rollout.coverage.path_lower);out<<",\"terminal\":";
  array(out,witness->rollout.coverage.terminal_lower);out<<",\"commands\":0,\"plant_advances\":0}\n";
}
INSTANTIATE_TEST_SUITE_P(AllTenFrozenFailures,FrozenReservation,testing::Range(0,10));

TEST(ContactReservation, InvalidBoundsClearHistoryAndOrdinarySolveRestoresZero)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);
  auto req=terminal_nmpc_replay::make_request(c,c.initial_state,c.initial_previous_control,0);
  TerminalNmpcSolver solver;ASSERT_TRUE(solver.solve(req).candidate);
  for(double value:std::array<double,4>{-1.0,NAN,INFINITY,1e12+1}) {
    TerminalConstraintLowerBounds lower;lower.terminal[0]=value;
    const auto result=solver.solve_with_lower_bounds(req,lower);
    EXPECT_EQ(result.semantic_status,TerminalSolveStatus::kInvalidInput);EXPECT_FALSE(result.solver_called);EXPECT_FALSE(result.candidate);
  }
  TerminalConstraintLowerBounds impossible;impossible.terminal[0]=2;
  const auto failed=solver.solve_with_lower_bounds(req,impossible);EXPECT_FALSE(failed.candidate);
  const auto normal=solver.solve(req);ASSERT_TRUE(normal.candidate);EXPECT_FALSE(normal.warm_start_accepted);
  terminal_nmpc_replay::write_result_json("restored_zero_bounds.json",normal);
}
TEST(ContactReservation, WholeCoverageDeductionIsMonotoneAndInvalidStructureRejected)
{
  auto in=window_test::input(kScene,TerminalNmpcClosedLoop::reference_scenario(kScene).initial_state,
    TerminalNmpcClosedLoop::reference_scenario(kScene).initial_previous_control,0,1).forecast;
  in.request.fixed_terminal_time_s=1001;in.terminal_interval_begin_s=1001;
  TerminalNmpcSolver solver;auto solve=solver.solve(in.request);ASSERT_TRUE(solve.candidate);
  ContactPredictionGuard guard(in.request.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(guard.ingest(in.packet,1000),ContactPredictionStatus::kAccepted);
  ContactCandidateRolloutRequest roll;roll.initial=in.initial;roll.points=in.points;roll.terminal_interval_begin_s=1001;
  for(int k=0;k<20;++k){roll.holds.push_back({in.request.trajectory.epoch_origin_s+in.request.trajectory.node_times_s[k+1],solve.candidate->u[k],in.thrust_error_n,in.rate_error_radps});}
  auto covered=ContactCandidateRollout::build(guard,roll);ASSERT_TRUE(covered.plan);ASSERT_TRUE(covered.coverage.valid);
  TerminalConstraintLowerBounds zero;const auto first=ContactCandidateReservation::advance(in.request,*solve.candidate,covered,zero);ASSERT_TRUE(first);
  auto bad=covered;bad.coverage.terminal_lower[0]=NAN;EXPECT_FALSE(ContactCandidateReservation::advance(in.request,*solve.candidate,bad,zero));
  bad=covered;bad.plan->cells[0].hold_sequence=0;EXPECT_FALSE(ContactCandidateReservation::advance(in.request,*solve.candidate,bad,zero));
  auto larger_roll=roll;larger_roll.initial.execution.uav={.0002,.0002,.0002,.0002};
  for(auto & h:larger_roll.holds){h.thrust_error_n*=2;h.rate_error_radps*=2;}
  auto larger_packet=in.packet;for(auto & p:larger_packet.points){p.error={.0002,.0002,.0002,.0002};}
  ContactPredictionGuard larger_guard(in.request.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(larger_guard.ingest(larger_packet,1000),ContactPredictionStatus::kAccepted);
  const auto larger=ContactCandidateRollout::build(larger_guard,larger_roll);ASSERT_TRUE(larger.plan);ASSERT_TRUE(larger.coverage.valid);
  const auto next=ContactCandidateReservation::advance(in.request,*solve.candidate,larger,*first);ASSERT_TRUE(next);
  for(int k=0;k<20;++k){for(int j=0;j<39;++j){EXPECT_GE(next->path[k][j],first->path[k][j]);}}
  for(int j=0;j<42;++j){EXPECT_GE(next->terminal[j],first->terminal[j]);}
  terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;terminal_nmpc_replay::write_snapshot_json("formula_request.json",snapshot);
  terminal_nmpc_replay::write_result_json("formula_result.json",solve);
  auto out=fresh("formula.json");out<<"{\"cell_lower\":[";
  for(std::size_t k=0;k<covered.coverage.cells.size();++k){if(k){out<<',';}array(out,covered.coverage.cells[k].path_lower);}
  out<<"],\"terminal_lower\":";array(out,covered.coverage.terminal_lower);
  out<<",\"path_bounds\":[";for(int k=0;k<20;++k){if(k){out<<',';}array(out,first->path[k]);}
  out<<"],\"terminal_bounds\":";array(out,first->terminal);out<<"}\n";
}
TEST(ContactReservation, SameRequestSeedRequiresCompleteIdentityAndOnlyValidatedHistory)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);
  auto req=terminal_nmpc_replay::make_request(c,c.initial_state,c.initial_previous_control,0);
  req.fixed_terminal_time_s=1001;TerminalConstraintLowerBounds zero;
  TerminalNmpcSolver same;const auto nominal=same.solve(req);ASSERT_TRUE(nominal.candidate);
  const auto seeded=same.solve_with_lower_bounds(req,zero);ASSERT_TRUE(seeded.candidate);ASSERT_FALSE(seeded.warm_start_accepted);
  ASSERT_FALSE(seeded.attempts.empty());EXPECT_EQ(seeded.attempts[0].initialization,"SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL");
  for(int k=0;k<20;++k){EXPECT_EQ(Eigen::Map<const Eigen::Vector4d>(seeded.attempts[0].initial.u[k].data()),TerminalNominalModel::pack_control(nominal.candidate->u[k]));}
  for(int kind=0;kind<4;++kind){
    TerminalNmpcSolver isolated;ASSERT_TRUE(isolated.solve(req).candidate);auto changed=req;
    if(kind==0){++changed.request_sequence;}
    if(kind==1){changed.x0.position_com_ned_m.x()+=.00001;}
    if(kind==2){changed.trajectory.nodes.back().position_ned_m.x()+=.00001;}
    if(kind==3){changed.variant=TerminalNmpcVariant::kCenterRelative;}
    const auto result=isolated.solve_with_lower_bounds(changed,zero);ASSERT_FALSE(result.attempts.empty());
    EXPECT_NE(result.attempts[0].initialization,"SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL");
    for(int k=0;k<20;++k){EXPECT_EQ(Eigen::Map<const Eigen::Vector4d>(result.attempts[0].initial.u[k].data()),TerminalNominalModel::pack_control(changed.previous_control));}
  }
}
TEST(ContactReservation, ExplicitLargeErrorsRejectAndClearHistoryWithoutCommandOrAdvance)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kCombined);
  auto in=window_test::input(TerminalOfflineScenarioId::kCombined,c.initial_state,c.initial_previous_control,0,1,100).forecast;
  in.request.fixed_terminal_time_s=1001;in.terminal_interval_begin_s=1001;
  ASSERT_TRUE(in.reserve_constraint_margins);ContactTerminalCandidate planner(in.request.expected_epoch);
  const auto before=TerminalNominalModel::pack_state(in.request.x0);const auto r=planner.evaluate(in);
  EXPECT_NE(r.status,ContactTerminalStatus::kBound);ASSERT_TRUE(planner.diagnostics());EXPECT_FALSE(planner.diagnostics()->candidate);
  EXPECT_EQ(TerminalNominalModel::pack_state(in.request.x0),before);
  auto small=window_test::input(TerminalOfflineScenarioId::kCombined,c.initial_state,c.initial_previous_control,1,1).forecast;
  small.request.fixed_terminal_time_s=1001.05;small.terminal_interval_begin_s=1001.05;
  const auto fresh=planner.evaluate(small);ASSERT_EQ(fresh.status,ContactTerminalStatus::kBound)<<fresh.reason;
  ASSERT_TRUE(planner.diagnostics());EXPECT_FALSE(planner.diagnostics()->warm_start_accepted);
}
}
}
