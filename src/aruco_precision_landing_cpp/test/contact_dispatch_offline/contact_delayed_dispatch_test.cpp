// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_window_offline/contact_window_protocol_test.cpp"
#include "frozen_delays.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
Eigen::Vector4d dispatch_ball(const ContactRigidBodyErrorBounds & b)
{return {b.position_m,b.velocity_mps,b.orientation_rad,b.angular_velocity_radps};}
void dispatch_identity(std::ostream & o,const ContactWindowDispatch & d)
{array(o,std::array<double,7>{double(d.epoch),double(d.binder_generation),double(d.owner_generation),
  double(d.request_sequence),d.creation_time_s,d.adoption_time_s,d.hold_end_s});}
AttitudeSnapshot dispatch_reference(const Eigen::Quaterniond & q,double t)
{
  auto r=ownership_test::reference(t,synthetic_epoch());r.quaternion_wxyz={q.w(),q.x(),q.y(),q.z()};return r;
}
ContactWindowReceipt receipt_for(const ContactWindowEvaluation & pending,const ContactAdoptedControl & previous,
  const TerminalNominalState & x,const Eigen::Quaterniond & reference)
{
  ContactWindowReceipt r;r.dispatch=*pending.dispatch;r.previous=previous;r.consumer_sequence=previous.sequence+1;
  r.current=pending.pending_evidence->initial;r.current.execution.state=x;
  r.current.execution.uav={.0001,.0001,.0001,.0001};
  r.reference=dispatch_reference(reference,r.dispatch.adoption_time_s);return r;
}
void delayed_episode(int id)
{
  const auto scene=static_cast<TerminalOfflineScenarioId>(id);
  const auto c=TerminalNmpcClosedLoop::reference_scenario(scene);Harness f;
  auto x=c.initial_state;auto reference=x.orientation_body_frd_to_ned;
  ContactAdoptedControl cache{c.initial_previous_control,999.996,synthetic_epoch(),1};
  auto old_metric=cache.control;const std::string name="scene_"+std::to_string(id);
  auto events=fresh(name+"_events.jsonl"),steps=fresh(name+"_steps.jsonl");events<<std::setprecision(17);steps<<std::setprecision(17);
  int adopted=0,samples=0,tail=0;double path_min=INFINITY,geometry_min=INFINITY,exact_error=0;
  for(int cycle=0;cycle<20;++cycle){const double now=1000+.05*cycle,target=1000+.05*(cycle+1);
    if(cycle<=2){f.refresh(now,cycle<2);}
    if(cycle<2){f.freeze(cache.control,now,reference);}
    auto in=input(scene,x,cache.control,cycle,f.task.generation());in.forecast.extrapolate_reservation_increments=true;
    in.forecast.initial.execution.previous_thrust_error_n=.001;in.forecast.initial.execution.previous_rate_error_radps=.0001;
    in.delayed_adopted_control=cache;in.reference=dispatch_reference(reference,now);
    if(cycle<2){in.terminal_times_s={target,1001};}
    const auto start=std::chrono::steady_clock::now();auto result=f.task.evaluate(in,f.owner,f.at(now));
    const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    source(name+"_tick_"+std::to_string(cycle),in);
    auto original=in.forecast.request;original.fixed_terminal_time_s=1001;
    snapshot(name+"_tick_"+std::to_string(cycle)+"_original",original,nullptr);
    events<<"{\"kind\":\"PLAN\",\"cycle\":"<<cycle<<",\"Tc\":"<<now<<",\"Ta\":"<<target<<",\"T\":1001,\"state\":"<<int(result.state)<<
      ",\"owner\":"<<int(f.owner.state())<<",\"eligible\":"<<(f.owner.terminal_output_eligible()?"true":"false")<<",\"reason\":"<<std::quoted(result.reason)<<
      ",\"wall_s\":"<<wall<<",\"cache_sequence\":"<<cache.sequence<<",\"cache_time\":"<<cache.adopted_time_s<<",\"x\":";
    array(events,TerminalNominalModel::pack_state(x));events<<",\"cache\":";array(events,TerminalNominalModel::pack_control(cache.control));
    events<<",\"reference\":";array(events,in.reference.quaternion_wxyz);events<<",\"dispatch\":";
    if(result.dispatch){dispatch_identity(events,*result.dispatch);}else{events<<"null";}
    events<<",\"retained_until\":";if(result.retained_control_until_s){events<<*result.retained_control_until_s;}else{events<<"null";}
    events<<",\"attempts\":[";
    for(std::size_t k=0;k<result.attempts.size();++k){if(k){events<<',';}const auto & a=result.attempts[k];
      events<<"{\"status\":"<<int(a.evaluation.status)<<",\"sequence\":"<<a.request_sequence<<",\"diagnostic\":";
      if(a.diagnostics){events<<a.diagnostics->elapsed_s;}else{events<<"null";}events<<'}';}
    events<<"]}\n";events.flush();
    for(std::size_t j=0;j<result.attempts.size();++j){const auto & a=result.attempts[j];
      if(!a.diagnostics){continue;}auto request=in.forecast;request.request.fixed_terminal_time_s=1001;
      request.request.request_sequence=a.request_sequence;request.terminal_interval_begin_s=1001;
      request.points.erase(std::remove_if(request.points.begin(),request.points.end(),[](const auto & p){return p.time_s>1001;}),request.points.end());
      const auto prefix=prepare_contact_delay_prefix(request,cache);ASSERT_TRUE(prefix.future)<<prefix.reason;
      snapshot(name+"_tick_"+std::to_string(cycle)+"_audit",prefix.future->request,&*a.diagnostics);
    }
    ASSERT_FALSE(result.command);ASSERT_FALSE(result.evidence);
    ASSERT_NE(result.state,State::RECOVER)<<id<<":"<<cycle<<":"<<result.reason;
    ASSERT_NE(result.state,State::ABORT)<<result.reason;
    if(cycle<2){ASSERT_EQ(result.attempts.size(),2U);EXPECT_EQ(result.attempts[0].evaluation.status,ContactTerminalStatus::kUnreachable);ASSERT_FALSE(result.dispatch);ASSERT_FALSE(result.retained_control_until_s);
      if(cycle==1){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(now+.001)));}}
    else if(cycle<19){ASSERT_TRUE(result.dispatch)<<id<<":"<<cycle;ASSERT_TRUE(result.pending_evidence);ASSERT_EQ(*result.retained_control_until_s,target);
      const auto & w=*result.pending_evidence;
      snapshot(name+"_tick_"+std::to_string(cycle)+"_future",w.request,&w.solve);
      auto balls=fresh(name+"_tick_"+std::to_string(cycle)+"_prepared.json");balls<<std::setprecision(17)<<"{\"ball\":";
      array(balls,dispatch_ball(w.initial.execution.uav));balls<<",\"prefix_path\":";array(balls,result.retained_prefix->coverage.path_lower);
      balls<<",\"path\":";array(balls,w.rollout.coverage.path_lower);balls<<",\"terminal\":";array(balls,w.rollout.coverage.terminal_lower);balls<<"}\n";
      if(cycle==2){EXPECT_FALSE(f.owner.terminal_output_eligible());}
    }else{ASSERT_FALSE(result.dispatch);ASSERT_EQ(*result.retained_control_until_s,1001);ASSERT_TRUE(result.retained_prefix->coverage.terminal_feasible);++tail;}
    TerminalNominalState analytic;ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,cache.control,c.model,target-now,&analytic));
    for(int j=0;j<10;++j){const double a=now+(target-now)*j/10,b=j==9?target:now+(target-now)*(j+1)/10,dt=b-a;
      TerminalContinuousEvaluation m;TerminalNominalState next;std::array<double,20> lower;
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,cache.control,old_metric,c.model,c.deck,a-1000,&m));
      ASSERT_TRUE(TerminalContinuousPlant::step(x,cache.control,c.model,dt,&next));
      ASSERT_TRUE(TerminalContinuousPlant::interval_lower_bounds(x,next,cache.control,c.model,c.deck,a-1000,dt,&lower));
      const double pm=*std::min_element(m.path_margins.begin(),m.path_margins.end());path_min=std::min(path_min,pm);
      geometry_min=std::min(geometry_min,*std::min_element(lower.begin(),lower.end()));
      steps<<"{\"a\":"<<a<<",\"b\":"<<b<<",\"cycle\":"<<cycle<<",\"cache_sequence\":"<<cache.sequence<<",\"cache_time\":"<<cache.adopted_time_s<<
        ",\"kind\":"<<std::quoted(cycle<2?"INDEPENDENT_APPROACH_HOLD":cycle==19?"QUALIFIED_TAIL":"POSITIVE_PENDING_OLD_CACHE")<<",\"x\":";
      array(steps,TerminalNominalModel::pack_state(x));steps<<",\"next\":";array(steps,TerminalNominalModel::pack_state(next));
      steps<<",\"u\":";array(steps,TerminalNominalModel::pack_control(cache.control));steps<<",\"old\":";
      array(steps,TerminalNominalModel::pack_control(old_metric));steps<<",\"geometry\":";array(steps,lower);steps<<",\"metrics\":";metrics(steps,m);steps<<"}\n";
      x=next;++samples;}
    exact_error=std::max(exact_error,(TerminalNominalModel::pack_state(x)-TerminalNominalModel::pack_state(analytic)).cwiseAbs().maxCoeff());
    const auto w=cache.control.body_rate_sp_frd_radps;
    if(w.norm()>0){reference*=Eigen::Quaterniond(Eigen::AngleAxisd((target-now)*w.norm(),w.normalized()));reference.normalize();}
    old_metric=cache.control;
    if(result.dispatch){f.refresh(target,false);const auto receipt=receipt_for(result,cache,x,reference);
      const auto begin=std::chrono::steady_clock::now();const auto accepted=f.task.accept_dispatch(receipt,f.owner,f.at(target));
      const double receipt_wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
      events<<"{\"kind\":\"RECEIPT\",\"Ta\":"<<target<<",\"descriptor\":";dispatch_identity(events,receipt.dispatch);
      events<<",\"wall_s\":"<<receipt_wall<<",\"reason\":"<<std::quoted(accepted.reason)<<",\"x\":";array(events,TerminalNominalModel::pack_state(x));
      events<<",\"reference\":";array(events,receipt.reference.quaternion_wxyz);events<<",\"observed_ball\":";
      array(events,dispatch_ball(receipt.current.execution.uav));events<<",\"adopted\":";
      if(accepted.command){array(events,TerminalNominalModel::pack_control(*accepted.command));}else{events<<"null";}events<<"}\n";events.flush();
      ASSERT_TRUE(accepted.command)<<id<<":"<<cycle<<":"<<accepted.reason;
      ASSERT_TRUE(accepted.evidence);ASSERT_TRUE(f.owner.terminal_output_eligible());
      cache={*accepted.command,target,synthetic_epoch(),receipt.consumer_sequence};++adopted;
    }
  }
  f.refresh(1001,false);auto end=input(scene,x,cache.control,20,f.task.generation());end.delayed_adopted_control=cache;
  end.reference=dispatch_reference(reference,1001);const auto stop=f.task.evaluate(end,f.owner,f.at(1001));
  EXPECT_EQ(stop.state,State::RECOVER);EXPECT_FALSE(stop.command);EXPECT_FALSE(stop.retained_control_until_s);
  TerminalContinuousEvaluation actual;ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,cache.control,cache.control,c.model,c.deck,1,&actual));
  auto summary=fresh(name+"_summary.json");summary<<std::setprecision(17)<<"{\"scene\":"<<id<<",\"duration_s\":1,\"samples\":"<<samples<<
    ",\"adopted\":"<<adopted<<",\"tail\":"<<tail<<",\"end_state\":"<<int(stop.state)<<",\"path_min\":"<<path_min<<",\"geometry_min\":"<<geometry_min<<
    ",\"exact_error\":"<<exact_error<<",\"actual_touchdown\":false,\"landing_success\":null,\"physical\":";
  array(summary,TerminalNominalModel::pack_parameters(c.model));summary<<",\"deck_config\":{\"motion\":"<<int(c.deck.motion)<<",\"origin_ned_m\":";
  array(summary,c.deck.origin_ned_m);summary<<",\"translation_velocity_ned_mps\":";array(summary,c.deck.translation_velocity_ned_mps);
  summary<<",\"heave_roll_pitch_amplitude_frequency_phase\":";array(summary,std::array<double,9>{c.deck.heave_amplitude_m,c.deck.heave_angular_frequency_radps,c.deck.heave_phase_rad,
    c.deck.roll_amplitude_rad,c.deck.roll_angular_frequency_radps,c.deck.roll_phase_rad,c.deck.pitch_amplitude_rad,c.deck.pitch_angular_frequency_radps,c.deck.pitch_phase_rad});
  summary<<"},\"actual_state\":";array(summary,TerminalNominalModel::pack_state(x));
  summary<<",\"actual\":";metrics(summary,actual);summary<<"}\n";
  EXPECT_EQ(samples,200);EXPECT_EQ(adopted,17);EXPECT_EQ(tail,1);EXPECT_GE(path_min,-1e-8);EXPECT_GT(geometry_min,0);
  EXPECT_GE(*std::min_element(actual.terminal_margins.begin(),actual.terminal_margins.end()),-1e-8);EXPECT_LE(exact_error,1e-10);
}
class ContactDelayedDispatchScenes : public ::testing::TestWithParam<int> {};
TEST_P(ContactDelayedDispatchScenes, EntireOriginalFixedTimePeriod)
{delayed_episode(GetParam());}
INSTANTIATE_TEST_SUITE_P(OriginalScenes,ContactDelayedDispatchScenes,::testing::Range(0,5));
TEST(ContactDelayedDispatch, InvalidReceiptsClearHistoryWithoutCommandsOrDirectPlantAdvance)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  auto log=fresh("negative_receipts.jsonl");log<<std::setprecision(17);
  for(int k=0;k<20;++k){Harness f(1);f.confirmed();ContactAdoptedControl cache{c.initial_previous_control,999.996,synthetic_epoch(),1};
    auto in=input(TerminalOfflineScenarioId::kStatic,c.initial_state,cache.control,0,f.task.generation());in.forecast.initial.execution.previous_thrust_error_n=.001;in.forecast.initial.execution.previous_rate_error_radps=.0001;
    in.delayed_adopted_control=cache;
    in.reference=dispatch_reference(Eigen::Quaterniond::Identity(),1000);in.forecast.extrapolate_reservation_increments=true;
    const auto pending=f.task.evaluate(in,f.owner,f.at(1000));ASSERT_TRUE(pending.dispatch)<<pending.reason;
    auto x=window_test::advance(c.initial_state,cache.control,c.model);const auto before=TerminalNominalModel::pack_state(x);
    auto r=receipt_for(pending,cache,x,Eigen::Quaterniond::Identity());auto clock=f.at(1000.05);
    switch(k){case 0:r.dispatch.request_sequence++;break;case 1:r.dispatch.owner_generation++;break;
      case 2:r.dispatch.binder_generation++;break;case 3:r.dispatch.epoch++;break;case 4:clock.now_s+=.001;break;
      case 5:clock.now_s-=.001;break;case 6:r.previous.sequence++;break;case 7:r.previous.adopted_time_s+=.001;break;
      case 8:r.previous.control.collective_thrust_n+=.01;break;case 9:r.consumer_sequence++;break;
      case 10:r.current.execution.state.position_com_ned_m.x()+=.01;break;case 11:r.current.execution.uav.velocity_mps=.1;break;
      case 12:r.current.execution.uav.orientation_rad=NAN;break;case 13:r.current.execution.parameters.mass_kg+=.01;break;
      case 14:r.reference.quaternion_wxyz={1,0,0,.01};break;case 15:r.reference.sample_time_s-=.01;break;
      case 16:r.current.source_sequence++;break;case 17:clock.reset=true;break;
      case 18:f.task.abort("registered manual abort",f.owner,f.at(1000.01));clock=f.at(1000.05);break;
      case 19:r.current.execution.state.velocity_com_ned_mps.y()=INFINITY;break;}
    const auto generation=f.task.generation();const auto rejected=f.task.accept_dispatch(r,f.owner,clock);
    EXPECT_FALSE(rejected.command)<<k;EXPECT_FALSE(rejected.evidence)<<k;EXPECT_FALSE(f.owner.terminal_output_eligible())<<k;
    EXPECT_TRUE(rejected.state==State::RECOVER||rejected.state==State::ABORT)<<k;
    EXPECT_EQ(before,TerminalNominalModel::pack_state(x));if(k!=18){EXPECT_GT(f.task.generation(),generation)<<k;}
    log<<"{\"case\":"<<k<<",\"state\":"<<int(rejected.state)<<",\"reason\":"<<std::quoted(rejected.reason)<<
      ",\"commands\":0,\"direct_plant_advances\":0}\n";
  }
}
TEST(ContactDelayedDispatch, MissingReceiptAndSourceFailureRevokePending)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  for(int k=0;k<2;++k){Harness f(1);f.confirmed();auto in=input(TerminalOfflineScenarioId::kStatic,c.initial_state,c.initial_previous_control,0,f.task.generation());
    in.forecast.initial.execution.previous_thrust_error_n=.001;in.forecast.initial.execution.previous_rate_error_radps=.0001;
    in.delayed_adopted_control=ContactAdoptedControl{c.initial_previous_control,999.996,synthetic_epoch(),1};in.reference=dispatch_reference(Eigen::Quaterniond::Identity(),1000);
    if(k==1){in.forecast.packet.tail_or_ood=true;}
    const auto r=f.task.evaluate(in,f.owner,f.at(1000));
    if(k==0){ASSERT_TRUE(r.dispatch);auto later=in;later.forecast.initial.now_s=1000.05;
      const auto bad=f.task.evaluate(later,f.owner,f.at(1000.05));EXPECT_EQ(bad.state,State::RECOVER);EXPECT_FALSE(bad.command);EXPECT_FALSE(bad.retained_control_until_s);}
    else{EXPECT_EQ(r.state,State::RECOVER);EXPECT_FALSE(r.dispatch);EXPECT_FALSE(r.command);EXPECT_FALSE(r.retained_control_until_s);}
  }
}
TEST(ContactDelayedDispatch, DuplicateReceiptAndCurrentReferenceMismatchRevokeEligibility)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  for(int k=0;k<2;++k){Harness f(1);f.confirmed();auto in=input(TerminalOfflineScenarioId::kStatic,c.initial_state,c.initial_previous_control,0,f.task.generation());
    ContactAdoptedControl cache{c.initial_previous_control,999.996,synthetic_epoch(),1};in.forecast.initial.execution.previous_thrust_error_n=.001;in.forecast.initial.execution.previous_rate_error_radps=.0001;
    in.delayed_adopted_control=cache;
    in.reference=dispatch_reference(Eigen::Quaterniond::Identity(),1000);const auto p=f.task.evaluate(in,f.owner,f.at(1000));ASSERT_TRUE(p.dispatch);
    const auto x=window_test::advance(c.initial_state,cache.control,c.model);auto r=receipt_for(p,cache,x,Eigen::Quaterniond::Identity());
    if(k==1){r.reference=dispatch_reference(Eigen::Quaterniond(Eigen::AngleAxisd(.01,Eigen::Vector3d::UnitX())),1000.05);}
    const auto a=f.task.accept_dispatch(r,f.owner,f.at(1000.05));
    if(k==0){ASSERT_TRUE(a.command)<<a.reason;const auto b=f.task.accept_dispatch(r,f.owner,f.at(1000.05));EXPECT_FALSE(b.command);EXPECT_EQ(b.state,State::RECOVER);}
    else{EXPECT_FALSE(a.command);EXPECT_EQ(a.state,State::RECOVER);}
    EXPECT_FALSE(f.owner.terminal_output_eligible());
  }
}
TEST(ContactDelayedDispatch, PendingCannotMoveToAnotherOwnerOrAcceptMeasurementReference)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  for(int k=0;k<2;++k){Harness f(1),other(1);f.confirmed();ContactAdoptedControl cache{c.initial_previous_control,999.996,synthetic_epoch(),1};
    auto in=input(TerminalOfflineScenarioId::kStatic,c.initial_state,cache.control,0,f.task.generation());
    in.forecast.initial.execution.previous_thrust_error_n=.001;in.forecast.initial.execution.previous_rate_error_radps=.0001;
    in.delayed_adopted_control=cache;in.reference=dispatch_reference(Eigen::Quaterniond::Identity(),1000);
    const auto pending=f.task.evaluate(in,f.owner,f.at(1000));ASSERT_TRUE(pending.dispatch);
    auto r=receipt_for(pending,cache,window_test::advance(c.initial_state,cache.control,c.model),Eigen::Quaterniond::Identity());
    if(k==1){r.reference.semantics=AttitudeSemantics::UNKNOWN;}
    const auto rejected=f.task.accept_dispatch(r,k==0?other.owner:f.owner,f.at(1000.05));
    EXPECT_FALSE(rejected.command);EXPECT_FALSE(f.owner.terminal_output_eligible());
    if(k==0){EXPECT_EQ(rejected.state,State::ABORT);EXPECT_FALSE(other.owner.terminal_output_eligible());}
    else{EXPECT_EQ(rejected.state,State::RECOVER);}
  }
}
TEST(ContactDelayedDispatch, DeclaredZeroAdoptedRateErrorCannotContainNonzeroObservedRateBall)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);Harness f(1);f.confirmed();
  ContactAdoptedControl cache{c.initial_previous_control,999.996,synthetic_epoch(),1};
  auto in=input(TerminalOfflineScenarioId::kStatic,c.initial_state,cache.control,0,f.task.generation());
  in.delayed_adopted_control=cache;in.reference=dispatch_reference(Eigen::Quaterniond::Identity(),1000);
  const auto p=f.task.evaluate(in,f.owner,f.at(1000));ASSERT_TRUE(p.dispatch);
  const auto r=receipt_for(p,cache,window_test::advance(c.initial_state,cache.control,c.model),Eigen::Quaterniond::Identity());
  const auto rejected=f.task.accept_dispatch(r,f.owner,f.at(1000.05));EXPECT_FALSE(rejected.command);EXPECT_EQ(rejected.state,State::RECOVER);
}

TEST(ContactDelayedDispatch, FourFrozenWarmDeadlineRequestsUseIdenticalSourceAndActualColdBinder)
{
  for(const auto & row:frozen_delays){const int scene=int(row[0]),cycle=int(row[1]);TerminalNominalState x;
    for(int j=0;j<3;++j){x.position_com_ned_m(j)=row[4+j];x.velocity_com_ned_mps(j)=row[7+j];}
    x.orientation_body_frd_to_ned={row[10],row[11],row[12],row[13]};TerminalNominalControl u;
    u.collective_thrust_n=row[24];for(int j=0;j<3;++j){u.body_rate_sp_frd_radps(j)=row[25+j];}
    ContactTerminalCandidate binder(synthetic_epoch());auto in=input(static_cast<TerminalOfflineScenarioId>(scene),x,u,cycle,binder.generation()).forecast;
    in.extrapolate_reservation_increments=true;in.initial.execution.previous_thrust_error_n=.001;in.initial.execution.previous_rate_error_radps=.0001;
    in.request.fixed_terminal_time_s=1001;in.request.request_sequence=std::uint64_t(row[2]);in.terminal_interval_begin_s=1001;
    in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1001;}),in.points.end());
    const auto prefix=prepare_contact_delay_prefix(in,{u,in.initial.now_s,synthetic_epoch(),1});ASSERT_TRUE(prefix.future)<<prefix.reason;
    const auto & future=*prefix.future;const auto state=TerminalNominalModel::pack_state(future.request.x0);
    for(int j=0;j<10;++j){EXPECT_EQ(state[j],row[14+j]);}
    ASSERT_EQ(TerminalNmpcSolver::active_horizon_steps(future.request),int(row[3]));
    const auto result=binder.evaluate(future);ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;
    const auto *w=binder.view({future.initial,1001,future.thrust_error_n,future.rate_error_radps,future.request.request_sequence});ASSERT_NE(w,nullptr);
    EXPECT_FALSE(w->solve.warm_start_accepted);snapshot("frozen_"+std::to_string(scene),w->request,&w->solve);
  }
}

}
}
