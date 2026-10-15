// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_recovery_offline/contact_recovery_handover_test.cpp"
#include "frozen_opportunities.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
AttitudeSnapshot opportunity_reference(const Eigen::Quaterniond & q,double t)
{
  auto r=ownership_test::reference(t,synthetic_epoch());r.quaternion_wxyz={q.w(),q.x(),q.y(),q.z()};return r;
}
Eigen::Vector4d opportunity_ball(const ContactRigidBodyErrorBounds & b)
{return {b.position_m,b.velocity_mps,b.orientation_rad,b.angular_velocity_radps};}
void opportunity_snapshot(const std::string & name,const TerminalSolveRequest & r,const TerminalSolveResult * s=nullptr)
{
  terminal_nmpc_replay::Snapshot saved;saved.request=r;terminal_nmpc_replay::write_snapshot_json(name+"_request.json",saved);
  if(s){terminal_nmpc_replay::write_result_json(name+"_result.json",*s);}
}
/** @brief 给定的合成候选带只枚举原源网格，不使用actual/evaluator判断可行性。 */
std::vector<double> offered_times(const TerminalSolveRequest & r,bool second)
{
  std::vector<double> out;
  for(double t:{1000.95,1001.0,1001.9,1001.95}){
    if(t<=r.request_time_s){continue;}
    if(!second&&t>1001){continue;}
    for(double node:r.trajectory.node_times_s){
      if(std::abs(r.trajectory.epoch_origin_s+node-t)<=1e-10){out.push_back(t);break;}
    }
  }
  return out;
}
/** @brief 原五scene的完整延迟采用/故障/独立恢复/再次机会实验，所有失败无plant副作用。
 * @param scene 原显式synthetic场景；mode=0完整，1无第二机会，2人工中止，3缺恢复反馈。
 * @note 独占写入每个mode/scene证据；只有本函数的独立执行器能采用缓存并推进plant。
 */
void opportunity_episode(int scene,int mode=0)
{
  const auto id=static_cast<TerminalOfflineScenarioId>(scene);const auto c=TerminalNmpcClosedLoop::reference_scenario(id);
  Harness f;NativePositionRateAdapter native(29.43);auto x=c.initial_state;auto reference=x.orientation_body_frd_to_ned;
  ContactAdoptedControl cache{c.initial_previous_control,999.996,synthetic_epoch(),1};auto old=cache.control;
  std::string producer="APPROACH";double t=1000,path_min=INFINITY,geometry_min=INFINITY,exact_error=0;
  int samples=0,natives=0,adoptions=0,recommitted=0,tail=0;std::optional<double> recovery_end,ack_time,terminal_time;
  const std::string name="scene_"+std::to_string(scene)+"_mode_"+std::to_string(mode);
  auto events=fresh(name+"_events.jsonl"),trace=fresh(name+"_steps.jsonl"),controls=fresh(name+"_native.csv");
  controls<<"group,step,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  const auto event=[&](const std::string & kind){events<<"{\"kind\":"<<std::quoted(kind)<<",\"time\":"<<t<<",\"state\":"<<int(f.task.state())
    <<",\"owner\":"<<int(f.owner.state())<<",\"generation\":"<<f.task.generation()<<",\"confirmed\":"<<(f.owner.recovery_confirmed()?"true":"false")
    <<",\"eligible\":"<<(f.owner.terminal_output_eligible()?"true":"false")<<"}\n";events.flush();};
  const auto adopt=[&](const TerminalNominalControl & u,const std::string & by){
    events<<"{\"kind\":\"ADOPT\",\"time\":"<<t<<",\"sequence\":"<<cache.sequence+1<<",\"producer\":"<<std::quoted(by)<<",\"u\":";
    array(events,TerminalNominalModel::pack_control(u));events<<",\"previous\":";array(events,TerminalNominalModel::pack_control(cache.control));events<<"}\n";
    cache={u,t,synthetic_epoch(),cache.sequence+1};producer=by;if(by=="TERMINAL"){++adoptions;if(ack_time){++recommitted;}}
  };
  // Failed API调用永不调用advance；正常pending证书或显式已授权20ms空窗才重放原缓存。
  const auto advance=[&](double end,const std::string & kind){
    ASSERT_GT(end,t);ASSERT_LE(cache.adopted_time_s,t);const double duration=end-t;
    TerminalNominalState analytic;ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,cache.control,c.model,duration,&analytic));
    while(t<end){const double h=std::min(.005,end-t);TerminalContinuousEvaluation v;TerminalNominalState next;std::array<double,20> lower;
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,cache.control,old,c.model,c.deck,t-1000,&v));
      ASSERT_TRUE(TerminalContinuousPlant::step(x,cache.control,c.model,h,&next));
      ASSERT_TRUE(TerminalContinuousPlant::interval_lower_bounds(x,next,cache.control,c.model,c.deck,t-1000,h,&lower));
      path_min=std::min(path_min,*std::min_element(v.path_margins.begin(),v.path_margins.end()));
      geometry_min=std::min(geometry_min,*std::min_element(lower.begin(),lower.end()));
      ASSERT_GE(path_min,-1e-8);ASSERT_GT(geometry_min,0);
      trace<<"{\"a\":"<<t<<",\"b\":"<<t+h<<",\"kind\":"<<std::quoted(kind)<<",\"cache_time\":"<<cache.adopted_time_s
        <<",\"cache_sequence\":"<<cache.sequence<<",\"producer\":"<<std::quoted(producer)<<",\"x\":";
      array(trace,TerminalNominalModel::pack_state(x));trace<<",\"next\":";array(trace,TerminalNominalModel::pack_state(next));trace<<",\"u\":";
      array(trace,TerminalNominalModel::pack_control(cache.control));trace<<",\"old\":";array(trace,TerminalNominalModel::pack_control(old));
      trace<<",\"geometry\":";array(trace,lower);trace<<",\"path\":";array(trace,v.path_margins);trace<<",\"terminal\":";
      array(trace,v.terminal_margins);trace<<",\"gap\":";array(trace,v.gap_m);trace<<"}\n";x=next;t+=h;++samples;
    }
    exact_error=std::max(exact_error,(TerminalNominalModel::pack_state(x)-TerminalNominalModel::pack_state(analytic)).cwiseAbs().maxCoeff());
    const auto w=cache.control.body_rate_sp_frd_radps;
    if(w.norm()>0){reference*=Eigen::Quaterniond(Eigen::AngleAxisd(duration*w.norm(),w.normalized()));reference.normalize();}
    old=cache.control;
  };
  const auto plan=[&](int cycle,bool second){
    auto in=input(id,x,cache.control,cycle,f.task.generation());in.forecast.extrapolate_reservation_increments=true;
    in.forecast.use_delayed_validated_history=true;
    in.forecast.initial.execution.previous_thrust_error_n=.001;in.forecast.initial.execution.previous_rate_error_radps=.0001;
    in.reference=opportunity_reference(reference,t);in.delayed_adopted_control=cache;
    in.terminal_times_s=mode==1&&second?std::vector<double>{}:offered_times(in.forecast.request,second);
    const auto before=TerminalNominalModel::pack_state(x);const auto begin=std::chrono::steady_clock::now();
    auto r=f.task.evaluate(in,f.owner,f.at(t));const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
    EXPECT_EQ(before,TerminalNominalModel::pack_state(x));EXPECT_FALSE(r.command);EXPECT_FALSE(r.evidence);
    const std::string tick=name+"_tick_"+std::to_string(cycle);save_tick(tick,in,r);
    events<<"{\"kind\":\"PLAN\",\"time\":"<<t<<",\"cycle\":"<<cycle<<",\"generation\":"<<f.task.generation()<<",\"state\":"<<int(r.state)
      <<",\"owner\":"<<int(f.owner.state())<<",\"eligible\":"<<(f.owner.terminal_output_eligible()?"true":"false")<<",\"reason\":"<<std::quoted(r.reason)
      <<",\"wall_s\":"<<wall<<",\"x\":";array(events,before);events<<",\"cache\":";array(events,TerminalNominalModel::pack_control(cache.control));
    events<<",\"cache_sequence\":"<<cache.sequence<<",\"cache_time\":"<<cache.adopted_time_s<<",\"offered\":";array(events,in.terminal_times_s);
    events<<",\"T\":";if(r.terminal_time_s){events<<*r.terminal_time_s;}else{events<<"null";}
    events<<",\"dispatch\":"<<(r.dispatch?"true":"false")<<",\"retained_until\":";
    if(r.retained_control_until_s){events<<*r.retained_control_until_s;}else{events<<"null";}
    events<<",\"attempts\":[";for(std::size_t j=0;j<r.attempts.size();++j){if(j){events<<',';}const auto & a=r.attempts[j];
      events<<"{\"T\":"<<a.terminal_time_s<<",\"sequence\":"<<a.request_sequence<<",\"status\":"<<int(a.evaluation.status)<<",\"reason\":"<<std::quoted(a.evaluation.reason)<<'}';
      if(a.diagnostics){auto request=in.forecast;request.request.fixed_terminal_time_s=a.terminal_time_s;request.request.request_sequence=a.request_sequence;
        request.terminal_interval_begin_s=a.terminal_time_s;request.points.erase(std::remove_if(request.points.begin(),request.points.end(),[&](const auto & p){return p.time_s>a.terminal_time_s;}),request.points.end());
        const auto prefix=prepare_contact_delay_prefix(request,cache);if(!prefix.future){throw std::runtime_error(prefix.reason);}
        opportunity_snapshot(tick+"_future_"+std::to_string(j),prefix.future->request,&*a.diagnostics);}
    }
    events<<"]}\n";events.flush();
    if(r.pending_evidence){opportunity_snapshot(tick+"_pending",r.pending_evidence->request,&r.pending_evidence->solve);
      auto o=fresh(tick+"_prepared.json");o<<"{\"ball\":";array(o,opportunity_ball(r.pending_evidence->initial.execution.uav));o<<",\"path\":";
      array(o,r.pending_evidence->rollout.coverage.path_lower);o<<",\"terminal\":";array(o,r.pending_evidence->rollout.coverage.terminal_lower);
      o<<",\"prefix_path\":";array(o,r.retained_prefix->coverage.path_lower);o<<"}\n";}
    return r;
  };
  const auto consume=[&](const ContactWindowEvaluation & pending,bool fault,bool manual){
    ASSERT_TRUE(pending.dispatch);ContactWindowReceipt r;r.dispatch=*pending.dispatch;r.previous=cache;r.consumer_sequence=cache.sequence+1;
    r.current=pending.pending_evidence->initial;r.current.execution.state=x;r.current.execution.uav={.0001,.0001,.0001,.0001};
    r.reference=opportunity_reference(reference,t);if(fault){++r.current.source_sequence;}
    const auto before=TerminalNominalModel::pack_state(x);const auto generation=f.task.generation();
    if(manual){f.task.abort("registered post-recovery manual abort",f.owner,f.at(t));}
    const auto begin=std::chrono::steady_clock::now();const auto out=f.task.accept_dispatch(r,f.owner,f.at(t));
    const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();EXPECT_EQ(before,TerminalNominalModel::pack_state(x));
    events<<"{\"kind\":\"RECEIPT\",\"time\":"<<t<<",\"Tc\":"<<r.dispatch.creation_time_s<<",\"T\":"<<pending.pending_evidence->request.fixed_terminal_time_s.value()
      <<",\"source_sequence\":"<<r.current.source_sequence<<",\"expected_source_sequence\":"<<pending.pending_evidence->initial.source_sequence
      <<",\"generation_before\":"<<generation<<",\"generation\":"<<f.task.generation()<<",\"state\":"<<int(out.state)<<",\"fault\":"<<(fault?"true":"false")
      <<",\"manual\":"<<(manual?"true":"false")<<",\"wall_s\":"<<wall<<",\"reason\":"<<std::quoted(out.reason)<<",\"x\":";array(events,before);
    events<<",\"observed_ball\":";array(events,opportunity_ball(r.current.execution.uav));events<<",\"reference\":";array(events,r.reference.quaternion_wxyz);
    events<<",\"new_command\":";if(out.command){array(events,TerminalNominalModel::pack_control(*out.command));}else{events<<"null";}
    events<<",\"direct_plant_advances\":0}\n";events.flush();
    if(fault||manual){ASSERT_FALSE(out.command);ASSERT_FALSE(out.evidence);ASSERT_FALSE(out.dispatch);ASSERT_FALSE(out.retained_control_until_s);
      ASSERT_EQ(out.state,manual?State::ABORT:State::RECOVER);if(fault){ASSERT_GT(f.task.generation(),generation);}ASSERT_FALSE(f.owner.terminal_output_eligible());}
    else{ASSERT_TRUE(out.command)<<out.reason;ASSERT_TRUE(out.evidence);ASSERT_TRUE(f.owner.terminal_output_eligible());adopt(*out.command,"TERMINAL");}
  };
  const auto native_step=[&](double dt){
    ASSERT_TRUE(f.owner.recovery_confirmed()||f.task.state()!=State::RECOVER);
    RigidPointKinematics g{x.position_com_ned_m,x.velocity_com_ned_mps,c.model.gravity_mps2*Eigen::Vector3d::UnitZ()-cache.control.collective_thrust_n/c.model.mass_kg*x.orientation_body_frd_to_ned.toRotationMatrix().col(2)};
    const auto b=shift_rigid_body_point(g,x.orientation_body_frd_to_ned,cache.control.body_rate_sp_frd_radps,Eigen::Vector3d::Zero(),-c.model.r_bg_body_m);ASSERT_TRUE(b);
    NativeExecutionState s{b->position_ned_m,b->velocity_ned_mps,b->acceleration_ned_mps2,x.orientation_body_frd_to_ned};
    auto sp=PositionControl::empty_trajectory_setpoint;sp.position[0]=0;sp.position[1]=0;sp.position[2]=-.38f;sp.yaw=0;
    const auto begin=std::chrono::steady_clock::now();const auto o=native.update(s,sp,dt);ASSERT_TRUE(o);controls<<"recovery,"<<natives<<','<<dt<<",29.43";
    for(const auto & v:{s.position_ned_m,s.velocity_ned_mps,s.acceleration_ned_mps2}){for(int j=0;j<3;++j){controls<<','<<v[j];}}
    controls<<','<<s.orientation_body_to_ned.w()<<','<<s.orientation_body_to_ned.x()<<','<<s.orientation_body_to_ned.y()<<','<<s.orientation_body_to_ned.z();
    for(auto v:sp.position){controls<<','<<v;}for(auto v:sp.velocity){controls<<','<<v;}for(auto v:sp.acceleration){controls<<','<<v;}
    controls<<','<<sp.yaw<<','<<sp.yawspeed<<','<<o->local.vx<<','<<o->local.vy<<','<<o->local.vz;
    for(auto v:o->local.acceleration){controls<<','<<v;}for(auto v:o->local.thrust){controls<<','<<v;}for(auto v:o->attitude.q_d){controls<<','<<v;}
    for(int j=0;j<3;++j){controls<<','<<o->body_rate_frd_radps[j];}controls<<','<<o->collective_thrust_n<<','<<o->attitude.thrust_body[2]<<'\n';
    adopt({o->collective_thrust_n,o->body_rate_frd_radps},"NATIVE_POSITION");++natives;
    reference=Eigen::Quaterniond(o->attitude.q_d[0],o->attitude.q_d[1],o->attitude.q_d[2],o->attitude.q_d[3]);reference.normalize();
    events<<"{\"kind\":\"NATIVE_COMPUTE\",\"time\":"<<t<<",\"wall_s\":"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()<<"}\n";
  };
  for(int k=0;k<4;++k){f.refresh(t,k<2);if(k<2){f.freeze(cache.control,t,reference);}const auto r=plan(k,false);
    ASSERT_NE(r.state,State::RECOVER)<<r.reason;ASSERT_NE(r.state,State::ABORT)<<r.reason;
    if(k>=2){ASSERT_TRUE(r.dispatch);ASSERT_EQ(*r.retained_control_until_s,1000+.05*(k+1));}
    if(k==1){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(t+.001)));}
    advance(1000+.05*(k+1),k<2?"APPROACH":"POSITIVE_PENDING_OLD_CACHE");
    if(r.dispatch){f.refresh(t,false);consume(r,k==3,false);}
  }
  ASSERT_EQ(t,1000.2);ASSERT_EQ(cache.adopted_time_s,1000.15);ASSERT_EQ(f.task.state(),State::RECOVER);
  const auto failure_state=x;event("RECEIPT_FAILURE_NO_DIRECT_ADVANCE");
  advance(1000.201,"AUTHORIZED_RECOVERY_GAP");f.refresh(t,false);
  advance(1000.202,"AUTHORIZED_RECOVERY_GAP");ASSERT_TRUE(f.owner.begin_recovery(f.at(t)));event("POSITION_REQUEST");
  advance(1000.21,"AUTHORIZED_RECOVERY_GAP");if(mode!=3){f.refresh(t,true);ASSERT_TRUE(f.owner.recovery_confirmed());event("POSITION_FEEDBACK");}
  advance(1000.22,"AUTHORIZED_RECOVERY_GAP");event("GAP_END_BEFORE_NATIVE_ADOPTION");
  if(mode==3){ASSERT_FALSE(f.owner.recovery_confirmed());ASSERT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(t)));
    auto in=input(id,x,cache.control,4,f.task.generation());const auto out=f.task.evaluate(in,f.owner,f.at(1001.001));
    ASSERT_EQ(out.state,State::ABORT);ASSERT_FALSE(out.command);events<<"{\"kind\":\"SOFTWARE_TIMEOUT\",\"time\":1001.001,\"physical_time\":"<<t<<",\"direct_plant_advances\":0}\n";
  }else{
    for(int j=0;j<16&&t<1000.95&&!recovery_end;++j){f.refresh(t,true);auto ignored=input(id,x,cache.control,4,f.task.generation());
      const auto out=f.task.evaluate(ignored,f.owner,f.at(t));ASSERT_EQ(out.state,State::RECOVER);ASSERT_FALSE(out.command);event("RECOVERY_WATCHDOG");
      const double end=j<10?1000.22+.05*(j+1):(j==10?1000.75:1000.75+.05*(j-10));native_step(j==10?.03:.05);advance(end,"NATIVE_RECOVERY");
      if(failure_state.position_com_ned_m.z()-x.position_com_ned_m.z()>=.05&&x.velocity_com_ned_mps.z()<0){recovery_end=t;}
    }
    ASSERT_TRUE(recovery_end)<<"actual recovery failed original budget";
    const int first=static_cast<int>(std::ceil((t-1000)/.05-1e-8));const double ack=1000+.05*first-.001;
    if(ack<=t){native_step(.05);advance(1000+.05*first+.049,"NATIVE_RECOVERY_ALIGNMENT");}else{advance(ack,"NATIVE_RECOVERY_ALIGNMENT");}
    f.refresh(t,true);ASSERT_TRUE(f.task.acknowledge_recovery(f.owner,f.at(t)));ack_time=t;event("ACTUAL_RECOVERY_ACK");
    const int start=static_cast<int>(std::llround((t+.001-1000)/.05));advance(1000+.05*start,"NATIVE_RECOVERY_ALIGNMENT");
    for(int k=start;k<=40;++k){ASSERT_DOUBLE_EQ(t,1000+.05*k);
      const bool position=f.owner.state()!=RuntimeControlOwnershipState::HANDOVER_REQUESTED&&f.owner.state()!=RuntimeControlOwnershipState::HANDOVER_CONFIRMED&&f.owner.state()!=RuntimeControlOwnershipState::TERMINAL_CONTROL;
      f.refresh(t,position);if(position){f.freeze(cache.control,t,reference);}const auto r=plan(k,true);
      if(r.state==State::RECOVER||r.state==State::ABORT){ASSERT_FALSE(r.dispatch);ASSERT_FALSE(r.retained_control_until_s);event("TASK_STOP_NO_DIRECT_ADVANCE");break;}
      if(r.terminal_time_s&&r.state==State::COMMIT){if(!terminal_time){terminal_time=r.terminal_time_s;}ASSERT_EQ(r.terminal_time_s,terminal_time);}
      if(r.dispatch||r.retained_control_until_s){ASSERT_EQ(*r.retained_control_until_s,1000+.05*(k+1));}
      else{native_step(.05);}
      if(f.owner.state()==RuntimeControlOwnershipState::HANDOVER_REQUESTED){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(t+.001)));}
      advance(1000+.05*(k+1),r.dispatch?"POSITIVE_PENDING_OLD_CACHE":r.retained_control_until_s?"QUALIFIED_TAIL":"NATIVE_WAIT");
      if(r.retained_control_until_s&&!r.dispatch){ASSERT_TRUE(r.retained_prefix->coverage.terminal_feasible);++tail;}
      if(r.dispatch){f.refresh(t,false);consume(r,false,mode==2&&std::abs(t-1001.2)<1e-10);if(f.task.state()==State::ABORT){event("MANUAL_STOP_NO_DIRECT_ADVANCE");break;}}
    }
  }
  TerminalContinuousEvaluation final;ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,cache.control,cache.control,c.model,c.deck,t-1000,&final));
  if(mode==0){ASSERT_TRUE(terminal_time);EXPECT_DOUBLE_EQ(t,*terminal_time);EXPECT_GE(*terminal_time,1001.9);EXPECT_GT(recommitted,0);EXPECT_EQ(tail,1);
    EXPECT_GE(*std::min_element(final.terminal_margins.begin(),final.terminal_margins.end()),-1e-8);EXPECT_EQ(f.task.state(),State::RECOVER);}
  if(mode==1){EXPECT_EQ(f.task.state(),State::RECOVER);EXPECT_EQ(recommitted,0);EXPECT_FALSE(terminal_time);}
  if(mode>=2){EXPECT_EQ(f.task.state(),State::ABORT);}EXPECT_LE(exact_error,1e-10);
  auto o=fresh(name+"_summary.json");o<<"{\"scene\":"<<scene<<",\"mode\":"<<mode<<",\"duration_s\":"<<t-1000<<",\"end_time\":"<<t<<",\"state\":"<<int(f.task.state())
    <<",\"samples\":"<<samples<<",\"native_commands\":"<<natives<<",\"adoptions\":"<<adoptions<<",\"recommitted\":"<<recommitted<<",\"tail\":"<<tail
    <<",\"path_min\":"<<path_min<<",\"geometry_min\":"<<geometry_min<<",\"exact_error\":"<<exact_error<<",\"recovery_end\":";
  if(recovery_end){o<<*recovery_end;}else{o<<"null";}o<<",\"ack_time\":";if(ack_time){o<<*ack_time;}else{o<<"null";}o<<",\"T\":";if(terminal_time){o<<*terminal_time;}else{o<<"null";}
  o<<",\"initial\":";array(o,TerminalNominalModel::pack_state(c.initial_state));o<<",\"actual_state\":";array(o,TerminalNominalModel::pack_state(x));
  o<<",\"failure_state\":";array(o,TerminalNominalModel::pack_state(failure_state));o<<",\"physical\":";array(o,TerminalNominalModel::pack_parameters(c.model));
  o<<",\"final_path\":";array(o,final.path_margins);o<<",\"final_terminal\":";array(o,final.terminal_margins);o<<",\"actual_touchdown\":false,\"landing_success\":null,\"failed_direct_advances\":0,\"runtime_qualified\":false,\"real_H_s\":0}\n";
}
class ContactOpportunityRecoveryScenes : public ::testing::TestWithParam<int> {};
TEST_P(ContactOpportunityRecoveryScenes, FullDelayedTwoOpportunitiesAndIndependentRecovery){opportunity_episode(GetParam());}
INSTANTIATE_TEST_SUITE_P(OriginalFive,ContactOpportunityRecoveryScenes,::testing::Values(0,1,2,3,4));
TEST(ContactOpportunityRecovery, NoSecondOfferedWindowUsesOriginalWaitBudget){opportunity_episode(0,1);}
TEST(ContactOpportunityRecovery, ManualAbortAfterRecoveryDoesNotAdoptPending){opportunity_episode(0,2);}
TEST(ContactOpportunityRecovery, MissingNewFeedbackStopsPhysicsAtAuthorizedGap){opportunity_episode(0,3);}
TEST(ContactOpportunityRecovery, CurrentEndpointRemainsInvalidAndEnumerationExcludesIt)
{
  Harness f;const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);
  auto in=input(kScene,c.initial_state,c.initial_previous_control,0,f.task.generation());in.terminal_times_s={1000,1001};
  const auto before=TerminalNominalModel::pack_state(c.initial_state);const auto out=f.tick(in);
  EXPECT_EQ(out.state,State::RECOVER);EXPECT_TRUE(out.attempts.empty());EXPECT_FALSE(out.command);EXPECT_FALSE(out.evidence);
  EXPECT_EQ(before,TerminalNominalModel::pack_state(c.initial_state));
  auto future=input(kScene,c.initial_state,c.initial_previous_control,19,f.task.generation());const auto offered=offered_times(future.forecast.request,true);
  EXPECT_EQ(offered,(std::vector<double>{1001,1001.9,1001.95}));
  auto o=fresh("current_endpoint_rejected.json");o<<"{\"state\":"<<int(out.state)<<",\"commands\":0,\"direct_plant_advances\":0}\n";
}
TEST(ContactOpportunityRecovery, FiveFrozenColdFailuresUseActualValidatedAdjacentHistory)
{
  for(const auto & row:frozen_opportunities){const int scene=int(row[0]);ContactTerminalCandidate binder(synthetic_epoch());
    const auto make=[&](int part){const int start=1+15*part;TerminalNominalState x;TerminalNominalControl u;
      for(int j=0;j<3;++j){x.position_com_ned_m(j)=row[start+1+j];x.velocity_com_ned_mps(j)=row[start+4+j];}
      x.orientation_body_frd_to_ned={row[start+7],row[start+8],row[start+9],row[start+10]};u.collective_thrust_n=row[start+11];
      for(int j=0;j<3;++j){u.body_rate_sp_frd_radps(j)=row[start+12+j];}
      auto in=input(static_cast<TerminalOfflineScenarioId>(scene),x,u,21+part,binder.generation()).forecast;
      in.use_delayed_validated_history=true;in.extrapolate_reservation_increments=true;
      in.initial.execution.previous_thrust_error_n=.001;in.initial.execution.previous_rate_error_radps=.0001;
      in.request.fixed_terminal_time_s=1001.9;in.request.request_sequence=std::uint64_t(row[start]);in.terminal_interval_begin_s=1001.9;
      in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1001.9;}),in.points.end());
      const auto prefix=prepare_contact_delay_prefix(in,{u,in.initial.now_s,synthetic_epoch(),1});
      if(!prefix.future){throw std::runtime_error(prefix.reason);}return *prefix.future;
    };
    auto first=make(0);ASSERT_EQ(binder.evaluate(first).status,ContactTerminalStatus::kBound);
    const auto * one=binder.view({first.initial,1001.9,first.thrust_error_n,first.rate_error_radps,first.request.request_sequence});ASSERT_NE(one,nullptr);
    const auto donor=*one;opportunity_snapshot("frozen_donor_"+std::to_string(scene),donor.request,&donor.solve);
    auto next=make(1);ASSERT_EQ(binder.evaluate(next).status,ContactTerminalStatus::kBound)<<scene;
    const auto * two=binder.view({next.initial,1001.9,next.thrust_error_n,next.rate_error_radps,next.request.request_sequence});ASSERT_NE(two,nullptr);
    ASSERT_FALSE(two->solve.attempts.empty());ASSERT_EQ(two->solve.attempts.front().initialization,"RESIZED_SHIFTED_PRIMAL");
    const auto & initial=two->solve.attempts.front().initial;
    for(int k=0;k<initial.active_steps;++k){const auto expected=TerminalNominalModel::pack_control(donor.solve.candidate->u[k+1]);
      for(int j=0;j<4;++j){EXPECT_DOUBLE_EQ(initial.u[k][j],expected[j]);}
      for(auto v:initial.pi[k]){EXPECT_DOUBLE_EQ(v,0);}for(auto v:initial.lam[k]){EXPECT_DOUBLE_EQ(v,0);}}
    for(auto v:initial.lam[initial.active_steps]){EXPECT_DOUBLE_EQ(v,0);}
    opportunity_snapshot("frozen_adjacent_"+std::to_string(scene),two->request,&two->solve);
    // Fresh/reset不能用外部candidate或失败末态；原cold失败保持同输入、无candidate。
    binder.reset(synthetic_epoch());next=make(1);const auto failed=binder.evaluate(next);
    EXPECT_EQ(failed.status,ContactTerminalStatus::kSolverRejected);ASSERT_TRUE(binder.diagnostics());
    EXPECT_FALSE(binder.diagnostics()->candidate);EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);
    opportunity_snapshot("frozen_reset_"+std::to_string(scene),next.request,&*binder.diagnostics());
    ++next.request.request_sequence;EXPECT_EQ(binder.evaluate(next).status,ContactTerminalStatus::kSolverRejected);
    ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);EXPECT_FALSE(binder.diagnostics()->candidate);
    opportunity_snapshot("frozen_after_failure_"+std::to_string(scene),next.request,&*binder.diagnostics());
  }
}
TEST(ContactOpportunityRecovery, ExplicitHistoryRejectsUnreservedOrUndelayedDomain)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);
  for(bool reserve:{false,true}){ContactTerminalCandidate binder(synthetic_epoch());
    auto in=input(kScene,c.initial_state,c.initial_previous_control,0,binder.generation()).forecast;
    in.use_delayed_validated_history=true;in.reserve_constraint_margins=reserve;in.request.fixed_terminal_time_s=1001;in.terminal_interval_begin_s=1001;
    EXPECT_EQ(binder.evaluate(in).status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(binder.diagnostics());
  }
}
TEST(ContactOpportunityRecovery, OriginalHeaveRefinementFailureUsesIdenticalFutureRequest)
{
  const auto & row=frozen_heave_refinement;ContactTerminalCandidate binder(synthetic_epoch());TerminalNominalState x;TerminalNominalControl u;
  for(int j=0;j<3;++j){x.position_com_ned_m(j)=row[2+j];x.velocity_com_ned_mps(j)=row[5+j];}
  x.orientation_body_frd_to_ned={row[8],row[9],row[10],row[11]};u.collective_thrust_n=row[12];
  for(int j=0;j<3;++j){u.body_rate_sp_frd_radps(j)=row[13+j];}
  auto in=input(static_cast<TerminalOfflineScenarioId>(int(row[0])),x,u,29,binder.generation()).forecast;
  in.use_delayed_validated_history=true;in.extrapolate_reservation_increments=true;in.initial.execution.previous_thrust_error_n=.001;in.initial.execution.previous_rate_error_radps=.0001;
  in.request.fixed_terminal_time_s=1001.9;in.request.request_sequence=std::uint64_t(row[1]);in.terminal_interval_begin_s=1001.9;
  in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[](const auto & p){return p.time_s>1001.9;}),in.points.end());
  const auto prefix=prepare_contact_delay_prefix(in,{u,in.initial.now_s,synthetic_epoch(),1});ASSERT_TRUE(prefix.future);
  const auto & future=*prefix.future;ASSERT_EQ(binder.evaluate(future).status,ContactTerminalStatus::kBound);
  const auto * w=binder.view({future.initial,1001.9,future.thrust_error_n,future.rate_error_radps,future.request.request_sequence});ASSERT_NE(w,nullptr);
  opportunity_snapshot("frozen_heave_refinement",w->request,&w->solve);
}
}
}
