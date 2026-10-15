// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include "contact_window_test_fixture.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
using namespace window_test;
using State=ContactWindowState;
using Owner=RuntimeControlOwnershipState;
ContactWindowInput seed(Harness &f,TerminalOfflineScenarioId id=TerminalOfflineScenarioId::kStatic,int cycle=0,double scale=1)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(id);
  return input(id,c.initial_state,c.initial_previous_control,cycle,f.task.generation(),scale);
}
void none(const ContactWindowEvaluation &r)
{
  EXPECT_FALSE(r.command);EXPECT_FALSE(r.evidence);
  for(const auto &a:r.attempts){if(a.diagnostics){EXPECT_FALSE(a.diagnostics->candidate);}}
}
TEST(ContactWindowTask, ActualFiniteSearchFailsShortTThenSelectsEarliestBoundWitness)
{
  Harness f(1);auto in=seed(f);in.terminal_times_s={1000.05,1001};const auto before=TerminalNominalModel::pack_state(in.forecast.request.x0);
  const auto r=f.tick(in);ASSERT_EQ(r.state,State::COMMIT)<<r.reason;ASSERT_EQ(r.attempts.size(),2U);
  EXPECT_EQ(r.attempts[0].evaluation.status,ContactTerminalStatus::kUnreachable);
  EXPECT_GT(r.attempts[0].evaluation.vertical_reachability.separation_lower_m,0.);
  EXPECT_FALSE(r.attempts[0].diagnostics);
  EXPECT_EQ(r.attempts[1].evaluation.status,ContactTerminalStatus::kBound);EXPECT_EQ(r.terminal_time_s,1001);
  EXPECT_EQ(r.intent,OfflineControlIntent::REQUEST_BODY_RATE);none(r);
  EXPECT_EQ(TerminalNominalModel::pack_state(in.forecast.request.x0),before);
  EXPECT_NE(r.attempts[0].request_sequence,r.attempts[1].request_sequence);
}
TEST(ContactWindowTask, HysteresisRequiresSameAbsoluteTAtDistinctTicks)
{
  Harness f;auto a=seed(f);auto r=f.tick(a);ASSERT_EQ(r.state,State::WAIT)<<r.reason;none(r);
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);r=f.tick(b);ASSERT_EQ(r.state,State::COMMIT)<<r.reason;
  EXPECT_EQ(r.terminal_time_s,1001);none(r);
}
TEST(ContactWindowTask, PendingOpportunityIsRevalidatedBeforeNewEarlierEndpoint)
{
  Harness f;auto a=seed(f);ASSERT_EQ(f.tick(a).state,State::WAIT);
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);b.terminal_times_s={1000.90,1001};
  const auto r=f.tick(b);ASSERT_FALSE(r.attempts.empty());
  EXPECT_EQ(r.attempts.front().terminal_time_s,1001);
  EXPECT_EQ(r.state,State::COMMIT)<<r.reason;EXPECT_EQ(r.terminal_time_s,1001);none(r);
}
TEST(ContactWindowTask, ChangedOpportunityAndNoWindowClearPendingConfirmation)
{
  Harness f;auto a=seed(f);ASSERT_EQ(f.tick(a).state,State::WAIT);
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);b.terminal_times_s.clear();auto r=f.tick(b);EXPECT_EQ(r.state,State::WAIT);none(r);
  auto c=seed(f,TerminalOfflineScenarioId::kStatic,2);r=f.tick(c);EXPECT_EQ(r.state,State::WAIT)<<r.reason;
  auto d=seed(f,TerminalOfflineScenarioId::kStatic,3);d.terminal_times_s={1001.05};r=f.tick(d);
  EXPECT_EQ(r.state,State::WAIT)<<r.reason;EXPECT_EQ(r.terminal_time_s,1001.05);none(r);
}
TEST(ContactWindowTask, RequestAcceptanceCannotProduceCommandWithoutIndependentFeedback)
{
  Harness f(1);auto a=seed(f);auto r=f.tick(a);ASSERT_EQ(r.state,State::COMMIT);none(r);
  ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(1000.001)));
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);r=f.tick(b);EXPECT_EQ(r.state,State::COMMIT);none(r);
  EXPECT_EQ(f.owner.observed_mode(),ObservedPx4ControlMode::POSITION);
}
TEST(ContactWindowTask, ActualCommandMatchesOwnedResultAndAllFrozenContinuityGates)
{
  Harness f(1);f.confirmed();auto a=seed(f);auto r=f.tick(a);ASSERT_TRUE(r.command)<<r.reason;ASSERT_TRUE(r.evidence);
  EXPECT_EQ(TerminalNominalModel::pack_control(*r.command),TerminalNominalModel::pack_control(r.evidence->solve.candidate->u[0]));
  EXPECT_TRUE(f.owner.terminal_output_eligible());EXPECT_EQ(f.owner.state(),Owner::TERMINAL_CONTROL);
  EXPECT_EQ(r.evidence->terminal_time_s,1001);EXPECT_EQ(r.evidence->request.request_sequence,r.attempts.back().request_sequence);
  EXPECT_GT(r.evidence->rollout.coverage.path_lower.minCoeff(),0);EXPECT_GT(r.evidence->rollout.coverage.terminal_lower.minCoeff(),0);
  EXPECT_LE(r.elapsed_s,1);
}
TEST(ContactWindowTask, MeasurementReferenceAndDiscontinuousReferenceNeverEmit)
{
  for(int j=0;j<2;++j){Harness f(1);f.confirmed();auto in=seed(f);in.reference=f.ref;in.reference.sample_time_s=1000;
    if(j==0){in.reference.semantics=AttitudeSemantics::MEASURED_BODY_FRD_TO_NED;}
    else{in.reference.quaternion_wxyz={std::cos(.2),std::sin(.2),0,0};}
    const auto r=f.task.evaluate(in,f.owner,f.at(1000));EXPECT_EQ(r.state,State::RECOVER)<<r.reason;none(r);
    EXPECT_FALSE(f.owner.terminal_output_eligible());}
}
TEST(ContactWindowTask, CommitLocksTAndDoesNotFollowAlternativeList)
{
  Harness f(1);auto a=seed(f);ASSERT_EQ(f.tick(a).state,State::COMMIT);
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);b.terminal_times_s={1001.05};auto r=f.tick(b);
  ASSERT_EQ(r.state,State::COMMIT)<<r.reason;ASSERT_EQ(r.attempts.size(),1U);EXPECT_EQ(r.attempts[0].terminal_time_s,1001);none(r);
}
TEST(ContactWindowTask, LargerUncertaintyRevokesCommitRatherThanRelaxingFeasibility)
{
  Harness f(1);auto a=seed(f,TerminalOfflineScenarioId::kCombined);ASSERT_EQ(f.tick(a).state,State::COMMIT);
  auto b=seed(f,TerminalOfflineScenarioId::kCombined,1,100);const auto r=f.tick(b);
  EXPECT_EQ(r.state,State::RECOVER)<<r.reason;none(r);ASSERT_EQ(r.attempts.size(),1U);
  EXPECT_TRUE(r.attempts[0].evaluation.reachability.not_excluded);
  EXPECT_EQ(r.attempts[0].evaluation.status,ContactTerminalStatus::kCoverageRejected);
}
TEST(ContactWindowTask, InfeasibleAndEmptySetsReturnFiniteWaitWithoutBackendCommands)
{
  for(int j=0;j<2;++j){Harness f;auto in=seed(f,TerminalOfflineScenarioId::kInfeasible);if(j){in.terminal_times_s.clear();}
    const auto r=f.tick(in);EXPECT_EQ(r.state,State::WAIT)<<r.reason;none(r);
    if(!j){ASSERT_EQ(r.attempts.size(),1U);EXPECT_EQ(r.attempts[0].evaluation.status,ContactTerminalStatus::kUnreachable);EXPECT_FALSE(r.attempts[0].diagnostics);}}
}
TEST(ContactWindowTask, HardPredictionFailuresBypassHysteresisAndClearPrivateHistory)
{
  for(int j=0;j<5;++j){Harness f;auto a=seed(f);ASSERT_EQ(f.tick(a).state,State::WAIT);
    auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);if(j==0){b.forecast.packet.channels[2].trusted_horizon_s=0;}
    if(j==1){b.forecast.packet.tail_or_ood=true;}if(j==2){b.forecast.packet.observation_time_s-=1;}
    if(j==3){b.forecast.initial.expected_generation+=1;}if(j==4){b.forecast.packet.points[10].mean.position_ned_m.x()+=.001;}
    const auto r=f.tick(b);EXPECT_EQ(r.state,State::RECOVER)<<r.reason;none(r);EXPECT_GT(f.task.generation(),1U);}
}
TEST(ContactWindowTask, InvalidSetCardinalityOrderDuplicateAndNonGridTReject)
{
  for(int j=0;j<6;++j){Harness f;auto in=seed(f);
    if(j==0){in.terminal_times_s.assign(21,1001);}if(j==1){in.terminal_times_s={1001,1000.95};}
    if(j==2){in.terminal_times_s={1001,1001};}if(j==3){in.terminal_times_s={NAN};}
    if(j==4){in.terminal_times_s={1000.975};}if(j==5){in.terminal_times_s={1000};}
    const auto r=f.tick(in);EXPECT_EQ(r.state,State::RECOVER)<<r.reason;EXPECT_TRUE(r.attempts.empty());none(r);}
}
TEST(ContactWindowTask, ClockFaultsLatchAbortAndCannotBeAcknowledgedAsRecovery)
{
  for(int j=0;j<7;++j){Harness f;auto a=seed(f);ASSERT_EQ(f.tick(a).state,State::WAIT);
    auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);auto clock=f.at(1000.05);
    if(j==0){clock.now_s=1000;}if(j==1){clock.now_s=999;}if(j==2){clock.now_s=NAN;}
    if(j==3){clock.epoch=2;}if(j==4){clock.reset=true;}if(j==5){clock.event_sequence=0;}
    if(j==6){clock.event_sequence-=1;}
    const auto r=f.task.evaluate(b,f.owner,clock);EXPECT_EQ(r.state,State::ABORT)<<j<<r.reason;none(r);
    EXPECT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(1000.06)));EXPECT_FALSE(f.owner.terminal_output_eligible());}
}
TEST(ContactWindowTask, ExactCurrentClockAndActualPreviousMismatchCannotConsumeOldWitness)
{
  Harness f(1);f.confirmed();auto a=seed(f);auto first=f.tick(a);ASSERT_TRUE(first.command)<<first.reason;
  auto x=advance(a.forecast.request.x0,*first.command,a.forecast.request.parameters);
  auto b=input(TerminalOfflineScenarioId::kStatic,x,*first.command,1,f.task.generation());b.forecast.request.previous_control.collective_thrust_n+=.001;
  b.forecast.initial.execution.previous_control=b.forecast.request.previous_control;
  const auto r=f.tick(b);EXPECT_EQ(r.state,State::RECOVER);none(r);EXPECT_TRUE(r.attempts.empty());
  Harness c;auto in=seed(c);auto clock=c.at(1000.001);const auto mismatch=c.task.evaluate(in,c.owner,clock);
  EXPECT_EQ(mismatch.state,State::RECOVER);none(mismatch);
}
TEST(ContactWindowTask, WaitMissionAndFixedTimeDeadlinesDoNotReset)
{
  Harness wait;auto a=seed(wait);a.terminal_times_s.clear();ASSERT_EQ(wait.tick(a).state,State::WAIT);
  auto b=seed(wait,TerminalOfflineScenarioId::kStatic,10);b.terminal_times_s.clear();auto r=wait.tick(b);EXPECT_EQ(r.state,State::RECOVER);none(r);
  Harness mission;auto c=seed(mission,TerminalOfflineScenarioId::kStatic,40);r=mission.tick(c);EXPECT_EQ(r.state,State::ABORT);none(r);
  Harness fixed(1);auto d=seed(fixed);ASSERT_EQ(fixed.tick(d).state,State::COMMIT);
  auto e=seed(fixed,TerminalOfflineScenarioId::kStatic,20);r=fixed.tick(e);EXPECT_EQ(r.state,State::RECOVER);none(r);
}
TEST(ContactWindowTask, IndependentRecoveryNeedsNewSourceFeedbackAndExplicitAck)
{
  Harness f;auto a=seed(f);a.forecast.packet.tail_or_ood=true;ASSERT_EQ(f.tick(a).state,State::RECOVER);
  EXPECT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(1000.01)));EXPECT_EQ(f.task.state(),State::RECOVER);
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);auto r=f.tick(b);EXPECT_EQ(r.intent,OfflineControlIntent::REQUEST_POSITION);none(r);
  EXPECT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(1000.06)));
  f.refresh(1000.07,true);ASSERT_TRUE(f.owner.recovery_confirmed());EXPECT_EQ(f.task.state(),State::RECOVER);
  ASSERT_TRUE(f.task.acknowledge_recovery(f.owner,f.at(1000.08)));EXPECT_EQ(f.task.state(),State::WAIT);
  EXPECT_EQ(f.owner.state(),Owner::APPROACH_CONTROL);EXPECT_FALSE(f.owner.terminal_output_eligible());
}
TEST(ContactWindowTask, MissingIndependentRecoverySourceAndTimeoutCannotEmitFallback)
{
  Harness f;auto a=seed(f);a.forecast.packet.tail_or_ood=true;ASSERT_EQ(f.tick(a).state,State::RECOVER);
  ASSERT_FALSE(f.owner.observe_recovery_source({},f.at(1000.01)));
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);auto r=f.tick(b);none(r);EXPECT_EQ(r.state,State::RECOVER);
  EXPECT_EQ(r.intent,OfflineControlIntent::NONE);EXPECT_FALSE(f.owner.recovery_request_pending());
  auto c=seed(f,TerminalOfflineScenarioId::kStatic,17);r=f.tick(c);EXPECT_EQ(r.state,State::ABORT);none(r);
}
TEST(ContactWindowTask, ManualAbortAndOwnershipFailureRevokeAllOutputs)
{
  Harness f(1);f.confirmed();auto a=seed(f);ASSERT_TRUE(f.tick(a).command);
  f.task.abort("manual test",f.owner,f.at(1000.01));EXPECT_EQ(f.task.state(),State::ABORT);EXPECT_FALSE(f.owner.terminal_output_eligible());
  auto b=seed(f,TerminalOfflineScenarioId::kStatic,1);none(f.tick(b));
  Harness owner(1);auto c=seed(owner);owner.owner.abort("independent owner fault",owner.at(999.999));
  auto r=owner.tick(c);EXPECT_EQ(r.state,State::RECOVER);none(r);EXPECT_TRUE(r.attempts.empty());
}
TEST(ContactWindowTask, AdjacentRealWarmControlVersusFailureRecoveryColdHistory)
{
  Harness warm(1),cold(1);warm.confirmed();cold.confirmed();auto a=seed(warm),b=seed(cold);
  auto first=warm.tick(a),other=cold.tick(b);ASSERT_TRUE(first.command)<<first.reason;ASSERT_TRUE(other.command)<<other.reason;
  const auto x=advance(a.forecast.request.x0,*first.command,a.forecast.request.parameters);
  auto next=input(TerminalOfflineScenarioId::kStatic,x,*first.command,1,warm.task.generation());
  auto r=warm.tick(next);ASSERT_TRUE(r.command)<<r.reason;EXPECT_TRUE(r.attempts[0].diagnostics->warm_start_accepted);
  // 失败事件不推进plant；x仅由此前真实command计算，恢复来源与终端预测独立。
  auto invalid=b;auto failure=cold.task.evaluate(invalid,cold.owner,cold.at(1000.025));EXPECT_EQ(failure.state,State::RECOVER);none(failure);
  ASSERT_TRUE(cold.owner.begin_recovery(cold.at(1000.026)));cold.refresh(1000.031,true);
  ASSERT_TRUE(cold.task.acknowledge_recovery(cold.owner,cold.at(1000.032)));
  cold.refresh(1000.039,true);cold.freeze(*first.command,1000.04);
  ASSERT_TRUE(cold.owner.request_handover(cold.at(1000.041)));cold.refresh(1000.049,false);
  next.forecast.initial.expected_generation=cold.task.generation();r=cold.tick(next);
  ASSERT_TRUE(r.command)<<r.reason;EXPECT_FALSE(r.attempts[0].diagnostics->warm_start_accepted);
}
TEST(ContactWindowTask, OwnerReplacementCannotKeepTwoInstancesEligible)
{
  Harness a(1),b(1);a.confirmed();b.confirmed();auto in=seed(a);auto first=a.tick(in);ASSERT_TRUE(first.command)<<first.reason;
  const auto x=advance(in.forecast.request.x0,*first.command,in.forecast.request.parameters);
  auto next=input(TerminalOfflineScenarioId::kStatic,x,*first.command,1,a.task.generation());
  next.reference=b.ref;next.reference.sample_time_s=1000.05;
  const auto r=a.task.evaluate(next,b.owner,b.at(1000.05));
  EXPECT_EQ(r.state,State::ABORT);none(r);
  EXPECT_FALSE(a.owner.terminal_output_eligible());EXPECT_FALSE(b.owner.terminal_output_eligible());
}
TEST(ContactWindowTask, NewTaskCannotAttachToAlreadyActiveOwner)
{
  Harness f(1);f.confirmed();auto in=seed(f);auto first=f.tick(in);ASSERT_TRUE(first.command)<<first.reason;
  const auto x=advance(in.forecast.request.x0,*first.command,in.forecast.request.parameters);
  ContactWindowTask other(synthetic_epoch(),policy(1));auto next=input(TerminalOfflineScenarioId::kStatic,x,*first.command,1,other.generation());
  next.reference=f.ref;next.reference.sample_time_s=1000.05;
  const auto r=other.evaluate(next,f.owner,f.at(1000.05));EXPECT_EQ(r.state,State::RECOVER);none(r);
  EXPECT_TRUE(r.attempts.empty());EXPECT_FALSE(f.owner.terminal_output_eligible());
}
TEST(ContactWindowTask, InvalidPolicyIsNotGivenRuntimeDefaults)
{
  for(int j=0;j<6;++j){auto p=policy();if(j==0){p.confirmation_count=0;}if(j==1){p.maximum_wait_s=0;}
    if(j==2){p.maximum_recovery_s=NAN;}if(j==3){p.mission_deadline_s=INFINITY;}if(j==4){p.thrust_scale_n=0;}if(j==5){p.evidence_source.clear();}
    EXPECT_THROW(ContactWindowTask(1,p),std::invalid_argument);}
}
template<class T> void values(std::ostream &o,const T &a)
{
  o<<'[';for(int k=0;k<a.size();++k){if(k){o<<',';}o<<a[k];}o<<']';
}
void exclusive(const std::string &name)
{if(std::filesystem::exists(name)){throw std::runtime_error("refuse existing evidence: "+name);}}
void export_attempts(const std::string &prefix,const ContactWindowInput &in,const ContactWindowEvaluation &r)
{
  exclusive(prefix+"_source.json");std::ofstream source(prefix+"_source.json");source<<std::setprecision(17);
  source<<"{\"sequence\":"<<in.forecast.packet.sequence<<",\"generation\":"<<in.forecast.initial.expected_generation<<
    ",\"origin\":"<<in.forecast.packet.origin_time_s<<",\"id\":"<<std::quoted(in.forecast.packet.artifact_id)<<
    ",\"initial_ball\":[0.0001,0.0001,0.0001,0.0001],\"held_error\":[0.001,0.0001],\"points\":[";
  for(std::size_t k=0;k<in.forecast.packet.points.size();++k){if(k){source<<',';}const auto &p=in.forecast.packet.points[k];const auto &m=p.mean;
    Eigen::Matrix<double,19,1> row;row<<in.forecast.packet.origin_time_s+m.relative_time_s,m.relative_time_s,m.position_ned_m,m.velocity_ned_mps,
      m.orientation_deck_to_ned.w(),m.orientation_deck_to_ned.x(),m.orientation_deck_to_ned.y(),m.orientation_deck_to_ned.z(),m.angular_velocity_ned_radps,
      p.error.position_ned_m,p.error.velocity_ned_mps,p.error.orientation_rad,p.error.angular_velocity_ned_radps;values(source,row);}
  source<<"]}\n";
  for(std::size_t j=0;j<r.attempts.size();++j){const auto &a=r.attempts[j];const auto stem=prefix+"_attempt_"+std::to_string(j);
    terminal_nmpc_replay::Snapshot s;s.request=in.forecast.request;s.request.fixed_terminal_time_s=a.terminal_time_s;
    s.request.request_sequence=a.request_sequence;s.initialization_available=false;
    exclusive(stem+"_request.json");terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",s);
    if(r.evidence && r.evidence->request.request_sequence==a.request_sequence){
      exclusive(stem+"_result.json");terminal_nmpc_replay::write_result_json(stem+"_result.json",r.evidence->solve);
    }else if(a.diagnostics){exclusive(stem+"_result.json");terminal_nmpc_replay::write_result_json(stem+"_result.json",*a.diagnostics);}
  }
}
TEST(ContactWindowTask, SixActualFullTaskEpisodesUseIndependentPlantAndNoFailureAdvance)
{
  for(int id=0;id<6;++id){const auto scene=static_cast<TerminalOfflineScenarioId>(id);
    const auto c=TerminalNmpcClosedLoop::reference_scenario(scene);Harness f;
    const auto stem="task_"+std::to_string(id);exclusive(stem+"_trace.jsonl");exclusive(stem+"_summary.json");
    std::ofstream trace(stem+"_trace.jsonl");trace<<std::setprecision(17);
    auto x=c.initial_state;auto previous=c.initial_previous_control;
    auto reference=c.initial_state.orientation_body_frd_to_ned;
    int executed=0,terminal_commands=0;bool completed=true;double minimum_path=INFINITY,max_exact_error=0;
    std::string failure;
    for(int cycle=0;cycle<20;++cycle){const double now=1000+.05*cycle;
      f.refresh(now,cycle<2);
      if(cycle<2){f.freeze(previous,now,reference);}
      f.ref.quaternion_wxyz={reference.w(),reference.x(),reference.y(),reference.z()};
      auto in=input(scene,x,previous,cycle,f.task.generation());
      const auto owner_before=f.owner.state();const auto task_before=f.task.state();
      auto r=f.tick(in);ASSERT_LE(f.complete_wall_s,1.0);export_attempts(stem+"_cycle_"+std::to_string(cycle),in,r);
      trace<<"{\"cycle\":"<<cycle<<",\"time\":"<<now<<",\"state_before\":"<<static_cast<int>(task_before)<<
        ",\"state\":"<<static_cast<int>(r.state)<<",\"owner_before\":"<<static_cast<int>(owner_before)<<
        ",\"owner\":"<<static_cast<int>(f.owner.state())<<",\"mode\":"<<static_cast<int>(f.owner.observed_mode())<<
        ",\"eligible\":"<<(f.owner.terminal_output_eligible()?"true":"false")<<",\"intent\":"<<static_cast<int>(r.intent)<<
        ",\"reason\":"<<std::quoted(r.reason)<<",\"T\":";
      if(r.terminal_time_s){trace<<*r.terminal_time_s;}else{trace<<"null";}
      trace<<",\"elapsed_s\":"<<r.elapsed_s<<",\"complete_wall_s\":"<<f.complete_wall_s<<",\"x_before\":";values(trace,TerminalNominalModel::pack_state(x));
      trace<<",\"previous\":";values(trace,TerminalNominalModel::pack_control(previous));
      trace<<",\"command\":";if(r.command){values(trace,TerminalNominalModel::pack_control(*r.command));}else{trace<<"null";}
      trace<<",\"attempts\":[";
      for(std::size_t j=0;j<r.attempts.size();++j){if(j){trace<<',';}const auto &a=r.attempts[j];
        trace<<"{\"sequence\":"<<a.request_sequence<<",\"T\":"<<a.terminal_time_s<<",\"status\":"<<static_cast<int>(a.evaluation.status)<<
          ",\"elapsed_s\":"<<a.evaluation.elapsed_s<<",\"solver_elapsed_s\":";
        if(a.diagnostics){trace<<a.diagnostics->elapsed_s;}else{trace<<"null";}trace<<'}';}
      trace<<']';
      if(r.evidence){trace<<",\"path_lower\":";values(trace,r.evidence->rollout.coverage.path_lower);
        trace<<",\"terminal_lower\":";values(trace,r.evidence->rollout.coverage.terminal_lower);}
      if(r.state==State::RECOVER || r.state==State::ABORT || id==5){
        completed=false;failure=r.reason;trace<<",\"plant_kind\":\"NONE\",\"x_after\":null}\n";break;}
      // WAIT/pending handover的保持来自独立approach实际输出，绝不使用失败candidate。
      const auto applied=r.command?*r.command:previous;
      if(!r.command){ASSERT_TRUE(cycle<2)<<r.reason;ASSERT_TRUE(f.owner.observed_mode()==ObservedPx4ControlMode::POSITION);}
      else{++terminal_commands;ASSERT_TRUE(r.evidence);ASSERT_EQ(r.attempts.back().evaluation.status,ContactTerminalStatus::kBound);}
      TerminalNominalState exact;ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,applied,c.model,.05,&exact));
      auto current=x;
      for(int j=0;j<10;++j){TerminalContinuousEvaluation evaluation;
        ASSERT_TRUE(TerminalContinuousPlant::evaluate(current,applied,previous,c.model,c.deck,.05*cycle+.005*j,&evaluation));
        minimum_path=std::min(minimum_path,*std::min_element(evaluation.path_margins.begin(),evaluation.path_margins.end()));
        TerminalNominalState next;ASSERT_TRUE(TerminalContinuousPlant::step(current,applied,c.model,.005,&next));current=next;}
      max_exact_error=std::max(max_exact_error,(TerminalNominalModel::pack_state(current)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff());
      // 独立控制reference沿已实际执行ideal rate右乘，不从测量姿态刷新reference。
      const auto w=applied.body_rate_sp_frd_radps;const double angle=w.norm()*.05;
      if(angle>0){reference=reference*Eigen::Quaterniond(Eigen::AngleAxisd(angle,w.normalized()));reference.normalize();}
      trace<<",\"plant_kind\":"<<std::quoted(r.command?"TERMINAL":"INDEPENDENT_APPROACH_HOLD")<<",\"applied\":";
      values(trace,TerminalNominalModel::pack_control(applied));trace<<",\"x_after\":";values(trace,TerminalNominalModel::pack_state(current));trace<<"}\n";
      x=current;previous=applied;++executed;
      if(cycle==1){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(now+.001)));}
    }
    TerminalContinuousEvaluation actual;ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,previous,previous,c.model,c.deck,.05*executed,&actual));
    minimum_path=std::min(minimum_path,*std::min_element(actual.path_margins.begin(),actual.path_margins.end()));
    const auto min_terminal=*std::min_element(actual.terminal_margins.begin(),actual.terminal_margins.end());
    std::ofstream summary(stem+"_summary.json");summary<<std::setprecision(17);
    summary<<"{\"scene\":"<<id<<",\"completed\":"<<(completed?"true":"false")<<",\"executed\":"<<executed<<
      ",\"terminal_commands\":"<<terminal_commands<<",\"executed_duration_s\":"<<.05*executed<<
      ",\"failure\":"<<std::quoted(failure)<<",\"actual_touchdown\":false,\"runtime_qualified\":false,\"real_H_s\":0,"<<
      "\"physical\":";values(summary,TerminalNominalModel::pack_parameters(c.model));
    summary<<",\"deck_config\":["<<static_cast<int>(c.deck.motion)<<',';values(summary,c.deck.origin_ned_m);summary<<',';
    values(summary,c.deck.translation_velocity_ned_mps);summary<<','<<c.deck.heave_amplitude_m<<','<<c.deck.heave_angular_frequency_radps<<','<<c.deck.heave_phase_rad<<
      ','<<c.deck.roll_amplitude_rad<<','<<c.deck.roll_angular_frequency_radps<<','<<c.deck.roll_phase_rad<<','<<c.deck.pitch_amplitude_rad<<
      ','<<c.deck.pitch_angular_frequency_radps<<','<<c.deck.pitch_phase_rad<<']';
    summary<<",\"actual_state\":";values(summary,TerminalNominalModel::pack_state(x));summary<<",\"actual_path_min\":"<<minimum_path<<
      ",\"actual_terminal_min\":"<<min_terminal<<",\"exact_zoh_max_error\":"<<max_exact_error<<",\"actual_path\":";
    values(summary,actual.path_margins);summary<<",\"actual_terminal\":";values(summary,actual.terminal_margins);
    summary<<",\"actual_gap\":";values(summary,actual.gap_m);summary<<",\"normal_speed\":";values(summary,actual.normal_speed_mps);
    summary<<",\"tangential_speed\":";values(summary,actual.tangential_speed_mps);summary<<",\"position_error\":";values(summary,actual.position_error_deck_m);
    summary<<",\"velocity_error\":";values(summary,actual.velocity_error_deck_mps);summary<<",\"attitude_error\":";values(summary,actual.attitude_error_rad);
    summary<<",\"angular_error\":";values(summary,actual.angular_rate_error_deck_radps);
    summary<<",\"smooth_impact\":["<<actual.smooth_impulse_ns<<','<<actual.smooth_energy_j<<','<<actual.smooth_separating_speed_mps<<
      "],\"raw_impact\":["<<actual.raw_impulse_ns<<','<<actual.raw_energy_j<<','<<actual.raw_separating_speed_mps<<"]}\n";
    std::cout<<"WINDOW_TASK_EPISODE "<<id<<" completed="<<completed<<" executed="<<executed<<" terminal_commands="<<terminal_commands<<" reason="<<failure<<std::endl;
    if(id==5){EXPECT_FALSE(completed);EXPECT_EQ(executed,0);EXPECT_EQ(terminal_commands,0);}
    else{EXPECT_TRUE(completed)<<id<<' '<<failure;EXPECT_EQ(executed,20);EXPECT_EQ(terminal_commands,18);
      EXPECT_GE(minimum_path,-1e-8);EXPECT_GE(min_terminal,-1e-8);EXPECT_LE(max_exact_error,1e-10);}
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
