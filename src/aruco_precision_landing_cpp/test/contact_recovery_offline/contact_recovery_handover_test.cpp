// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "contact_window_test_fixture.hpp"
#include "native_position_rate_adapter.hpp"
#include "aruco_precision_landing_cpp/coordinate_transform.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
using namespace window_test;
using State = ContactWindowState;
constexpr auto kScene = TerminalOfflineScenarioId::kStatic;
template<class T> void array(std::ostream &o, const T &v)
{ o << '['; for (int i=0; i<v.size(); ++i) {if(i){o<<',';}o<<v[i];}o<<']'; }
std::ofstream fresh(const std::string &name)
{
  if (std::filesystem::exists(name)) {throw std::runtime_error("refuse existing evidence: "+name);}
  std::ofstream o(name);o<<std::setprecision(17);return o;
}
void quat(std::ostream &o,const Eigen::Quaterniond &q)
{array(o,std::array<double,4>{q.w(),q.x(),q.y(),q.z()});}
void save_tick(const std::string &name,const ContactWindowInput &in,const ContactWindowEvaluation &r)
{
  auto o=fresh(name+"_source.json");const auto &p=in.forecast.packet;
  o<<"{\"generation\":"<<in.forecast.initial.expected_generation<<",\"origin\":"<<p.origin_time_s
   <<",\"sequence\":"<<p.sequence<<",\"tail_ood\":"<<(p.tail_or_ood?"true":"false")<<",\"points\":[";
  for(std::size_t j=0;j<p.points.size();++j){if(j){o<<',';}const auto &a=p.points[j];const auto &m=a.mean;
    Eigen::Matrix<double,19,1> v;v<<p.origin_time_s+m.relative_time_s,m.relative_time_s,m.position_ned_m,m.velocity_ned_mps,
      m.orientation_deck_to_ned.w(),m.orientation_deck_to_ned.x(),m.orientation_deck_to_ned.y(),m.orientation_deck_to_ned.z(),
      m.angular_velocity_ned_radps,a.error.position_ned_m,a.error.velocity_ned_mps,a.error.orientation_rad,a.error.angular_velocity_ned_radps;array(o,v);}
  o<<"]}\n";
  for(std::size_t j=0;j<r.attempts.size();++j){const auto &a=r.attempts[j];terminal_nmpc_replay::Snapshot s;
    s.request=in.forecast.request;s.request.fixed_terminal_time_s=a.terminal_time_s;s.request.request_sequence=a.request_sequence;
    terminal_nmpc_replay::write_snapshot_json(name+"_attempt_"+std::to_string(j)+"_request.json",s);
    const auto *result=r.evidence&&r.evidence->request.request_sequence==a.request_sequence?&r.evidence->solve:
      a.diagnostics?&*a.diagnostics:nullptr;
    if(result){terminal_nmpc_replay::write_result_json(name+"_attempt_"+std::to_string(j)+"_result.json",*result);}
  }
}
// 执行器缓存只能来自成功的实际采用，failed task返回不能制造或刷新它。
struct Adopted
{
  TerminalNominalControl control;double time;std::string producer;
};
/** @brief 只选有效已采用控制的离线重放；非法/未来采用不返回默认命令，无plant副作用。 */
std::optional<TerminalNominalControl> held(const std::optional<Adopted> &a,double now)
{
  if(!a||!std::isfinite(now)||!std::isfinite(a->time)||a->time>now||a->producer.empty()||
    !TerminalNominalModel::validate_control(a->control)){return std::nullopt;}
  return a->control;
}
TEST(ContactRecovery, HeldControlRequiresActualValidAdoptionAndKeepsOriginalTime)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);std::optional<Adopted> a;
  EXPECT_FALSE(held(a,1000.2));a=Adopted{c.initial_previous_control,1000.15,"TERMINAL"};
  EXPECT_FALSE(held(a,1000.14));EXPECT_FALSE(held(a,NAN));ASSERT_TRUE(held(a,1000.22));
  EXPECT_DOUBLE_EQ(a->time,1000.15);a->control.collective_thrust_n=NAN;EXPECT_FALSE(held(a,1000.22));
}
TEST(ContactRecovery, PositionFeedbackWithoutRequestDoesNotAuthorizeRecovery)
{
  Harness f;f.confirmed();f.owner.abort("registered source failure",f.at(1000.2));f.refresh(1000.21,true);
  EXPECT_FALSE(f.owner.recovery_confirmed());EXPECT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(1000.211)));
  EXPECT_FALSE(f.owner.terminal_output_eligible());
}
TEST(ContactRecovery, MissingNewFeedbackAndOriginalRecoveryBudgetAbortWithoutOutput)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);Harness f;
  auto in=input(kScene,c.initial_state,c.initial_previous_control,0,f.task.generation());in.forecast.packet.tail_or_ood=true;
  auto r=f.tick(in);ASSERT_EQ(r.state,State::RECOVER);ASSERT_FALSE(r.command);ASSERT_FALSE(r.evidence);
  f.refresh(1000.001,true);ASSERT_TRUE(f.owner.begin_recovery(f.at(1000.002)));
  // 只有请求前POSITION；没有新独立反馈，不能ACK；实际动作计数保持零。
  EXPECT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(1000.01)));
  auto clock=f.at(1000.81);r=f.task.evaluate(in,f.owner,clock);
  EXPECT_EQ(r.state,State::ABORT);EXPECT_FALSE(r.command);EXPECT_FALSE(r.evidence);EXPECT_FALSE(f.owner.terminal_output_eligible());
  auto o=fresh("missing_feedback.json");o<<"{\"state\":"<<static_cast<int>(r.state)<<",\"commands\":0,\"plant_advances\":0}\n";
}
TEST(ContactRecovery, ManualAbortAfterFeedbackPreventsTaskOutputAndAdvance)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(kScene);Harness f;
  auto in=input(kScene,c.initial_state,c.initial_previous_control,0,f.task.generation());in.forecast.packet.tail_or_ood=true;
  ASSERT_EQ(f.tick(in).state,State::RECOVER);f.refresh(1000.001,true);ASSERT_TRUE(f.owner.begin_recovery(f.at(1000.002)));
  f.refresh(1000.01,true);ASSERT_TRUE(f.owner.recovery_confirmed());f.task.abort("registered manual abort",f.owner,f.at(1000.011));
  const auto r=f.task.evaluate(in,f.owner,f.at(1000.02));EXPECT_EQ(r.state,State::ABORT);EXPECT_FALSE(r.command);EXPECT_FALSE(r.evidence);
  EXPECT_FALSE(f.task.acknowledge_recovery(f.owner,f.at(1000.021)));
  auto o=fresh("manual_abort.json");o<<"{\"state\":"<<static_cast<int>(r.state)<<",\"commands\":0,\"plant_advances\":0}\n";
}
/** @brief 在原有限预算/固定恢复目标上执行指定合成scene，保存全时段独占证据；失败不代造控制。 */
void continuous_recovery(TerminalOfflineScenarioId scene, bool require_full_T=false)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(scene);Harness f;NativePositionRateAdapter native(29.43);
  auto x=c.initial_state;auto previous=c.initial_previous_control;auto reference=x.orientation_body_frd_to_ned;
  std::optional<Adopted> adopted=Adopted{previous,1000,"APPROACH"};
  auto trace=fresh("trajectory.jsonl"),events=fresh("events.jsonl"),calls=fresh("task.jsonl"),controls=fresh("native.csv");
  controls<<"group,step,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  int steps=0,native_count=0,terminal_count=0,replanned_commands=0,failed_direct_advances=0;double t=1000,path_min=INFINITY,interval_min=INFINITY,zoh_error=0;
  bool path_ok=true;std::vector<double> complete_times;std::optional<double> recovery_end,ack_time,replanned_T;
  const auto event=[&](const std::string &kind,double now){events<<"{\"kind\":"<<std::quoted(kind)<<",\"time\":"<<now
    <<",\"state\":"<<static_cast<int>(f.task.state())<<",\"owner\":"<<static_cast<int>(f.owner.state())
    <<",\"confirmed\":"<<(f.owner.recovery_confirmed()?"true":"false")<<",\"eligible\":"<<(f.owner.terminal_output_eligible()?"true":"false")<<"}\n";};
  // 唯一离线消费方在成功采用时替换缓存；下面advance只读取该缓存，绝不读取失败结果。
  const auto adopt=[&](const TerminalNominalControl &u,const std::string &producer){
    adopted=Adopted{u,t,producer};events<<"{\"kind\":\"ADOPT\",\"time\":"<<t<<",\"producer\":"<<std::quoted(producer)<<",\"u\":";
    array(events,TerminalNominalModel::pack_control(u));events<<",\"previous\":";array(events,TerminalNominalModel::pack_control(previous));events<<"}\n";
  };
  const auto advance_to=[&](double end,const std::string &kind){
    const auto u=held(adopted,t);ASSERT_TRUE(u);ASSERT_GT(end,t);const auto start=x;const double dt=end-t;TerminalNominalState exact;
    ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(start,*u,c.model,dt,&exact));
    while(t<end){const double h=std::min(.005,end-t);TerminalContinuousEvaluation v;TerminalNominalState next;std::array<double,20> lower;
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,*u,previous,c.model,c.deck,t-1000,&v));
      ASSERT_TRUE(TerminalContinuousPlant::step(x,*u,c.model,h,&next));
      ASSERT_TRUE(TerminalContinuousPlant::interval_lower_bounds(x,next,*u,c.model,c.deck,t-1000,h,&lower));
      const auto pm=*std::min_element(v.path_margins.begin(),v.path_margins.end()),im=*std::min_element(lower.begin(),lower.end());
      path_min=std::min(path_min,pm);interval_min=std::min(interval_min,im);path_ok=path_ok&&pm>=-1e-8&&im>0;
      trace<<"{\"kind\":"<<std::quoted(kind)<<",\"time\":"<<t<<",\"dt\":"<<h<<",\"adoption_time\":"<<adopted->time<<",\"producer\":"<<std::quoted(adopted->producer)
        <<",\"x\":";array(trace,TerminalNominalModel::pack_state(x));trace<<",\"u\":";array(trace,TerminalNominalModel::pack_control(*u));
      trace<<",\"previous\":";array(trace,TerminalNominalModel::pack_control(previous));trace<<",\"next\":";array(trace,TerminalNominalModel::pack_state(next));
      trace<<",\"path\":";array(trace,v.path_margins);trace<<",\"terminal\":";array(trace,v.terminal_margins);trace<<",\"gap\":";array(trace,v.gap_m);
      trace<<",\"interval\":";array(trace,lower);trace<<"}\n";x=next;t+=h;++steps;
    }
    zoh_error=std::max(zoh_error,(TerminalNominalModel::pack_state(x)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff());
    const auto w=u->body_rate_sp_frd_radps;const double angle=dt*w.norm();
    if(angle>0){reference=reference*Eigen::Quaterniond(Eigen::AngleAxisd(angle,w.normalized()));reference.normalize();}
    previous=*u;
  };
  const auto tick=[&](int cycle,bool ood,bool initial){
    f.ref.quaternion_wxyz={reference.w(),reference.x(),reference.y(),reference.z()};
    auto in=input(scene,x,previous,cycle,f.task.generation());in.forecast.packet.tail_or_ood=ood;
    in.forecast.extrapolate_reservation_increments=require_full_T;
    if(initial&&cycle<2){in.terminal_times_s={in.forecast.request.trajectory.epoch_origin_s+in.forecast.request.trajectory.node_times_s[1],1001};}
    else {in.terminal_times_s={replanned_T?*replanned_T:1001};}
    const auto before=TerminalNominalModel::pack_state(x);const auto generation=f.task.generation();auto r=f.tick(in);
    complete_times.push_back(f.complete_wall_s);save_tick("tick_"+std::to_string(cycle),in,r);
    calls<<"{\"cycle\":"<<cycle<<",\"time\":"<<t<<",\"input_time\":"<<in.forecast.initial.now_s<<",\"generation_before\":"<<generation
      <<",\"generation\":"<<f.task.generation()<<",\"state\":"<<static_cast<int>(r.state)<<",\"reason\":"<<std::quoted(r.reason)<<",\"T\":";
    if(r.terminal_time_s){calls<<*r.terminal_time_s;}else{calls<<"null";}
    calls<<",\"command\":";if(r.command){array(calls,TerminalNominalModel::pack_control(*r.command));}else{calls<<"null";}
    calls<<",\"evidence\":"<<(r.evidence?"true":"false")<<",\"x\":";array(calls,before);calls<<",\"previous\":";array(calls,TerminalNominalModel::pack_control(previous));
    calls<<",\"reference\":";quat(calls,reference);calls<<",\"attempts\":[";
    for(std::size_t j=0;j<r.attempts.size();++j){if(j){calls<<',';}const auto &a=r.attempts[j];
      calls<<"{\"T\":"<<a.terminal_time_s<<",\"sequence\":"<<a.request_sequence<<",\"status\":"<<static_cast<int>(a.evaluation.status)
        <<",\"reason\":"<<std::quoted(a.evaluation.reason)<<'}';}
    calls<<']';if(r.evidence){calls<<",\"path_lower\":";array(calls,r.evidence->rollout.coverage.path_lower);
      calls<<",\"terminal_lower\":";array(calls,r.evidence->rollout.coverage.terminal_lower);}
    calls<<",\"complete_wall_s\":"<<f.complete_wall_s<<",\"elapsed_s\":"<<r.elapsed_s<<",\"direct_plant_advances\":0}\n";
    EXPECT_EQ(before,TerminalNominalModel::pack_state(x));return r;
  };
  for(int k=0;k<4;++k){const double now=1000+.05*k;ASSERT_DOUBLE_EQ(t,now);f.refresh(now,k<2);if(k<2){f.freeze(previous,now,reference);}
    const auto r=tick(k,false,true);ASSERT_FALSE(r.state==State::RECOVER||r.state==State::ABORT);
    if(r.command){ASSERT_TRUE(r.evidence);ASSERT_TRUE(f.owner.terminal_output_eligible());adopt(*r.command,"TERMINAL");++terminal_count;}
    advance_to(1000+.05*(k+1),k<2?"APPROACH":"TERMINAL");
    if(k==1){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(now+.001)));}
  }
  f.refresh(t,false);const auto generation=f.task.generation();const auto failure=tick(4,true,true);
  ASSERT_EQ(failure.state,State::RECOVER);ASSERT_FALSE(failure.command);ASSERT_FALSE(failure.evidence);ASSERT_FALSE(f.owner.terminal_output_eligible());
  ASSERT_GT(f.task.generation(),generation);const auto failure_state=x;const auto failure_control=previous;event("SOURCE_FAILURE_NO_DIRECT_ADVANCE",t);
  advance_to(1000.201,"GAP_HELD_ADOPTED_TERMINAL");f.refresh(t,false);event("SOURCE_REFRESH",t);
  advance_to(1000.202,"GAP_HELD_ADOPTED_TERMINAL");ASSERT_TRUE(f.owner.begin_recovery(f.at(t)));event("POSITION_REQUEST",t);
  ASSERT_FALSE(f.owner.recovery_confirmed());advance_to(1000.21,"GAP_HELD_ADOPTED_TERMINAL");f.refresh(t,true);
  ASSERT_TRUE(f.owner.recovery_confirmed());ASSERT_EQ(f.task.state(),State::RECOVER);event("POSITION_FEEDBACK",t);
  advance_to(1000.22,"GAP_HELD_ADOPTED_TERMINAL");const auto gap_end=x;event("GAP_END_BEFORE_NATIVE_ADOPTION",t);
  const auto native_step=[&](double dt){
    const auto begin=std::chrono::steady_clock::now();RigidPointKinematics g;
    g.position_ned_m=x.position_com_ned_m;g.velocity_ned_mps=x.velocity_com_ned_mps;
    g.acceleration_ned_mps2=c.model.gravity_mps2*Eigen::Vector3d::UnitZ()-previous.collective_thrust_n/c.model.mass_kg*x.orientation_body_frd_to_ned.toRotationMatrix().col(2);
    const auto b=shift_rigid_body_point(g,x.orientation_body_frd_to_ned,previous.body_rate_sp_frd_radps,Eigen::Vector3d::Zero(),-c.model.r_bg_body_m);
    ASSERT_TRUE(b);NativeExecutionState s{b->position_ned_m,b->velocity_ned_mps,b->acceleration_ned_mps2,x.orientation_body_frd_to_ned};
    auto sp=PositionControl::empty_trajectory_setpoint;sp.position[0]=0;sp.position[1]=0;sp.position[2]=-.38f;sp.yaw=0;
    ASSERT_TRUE(f.owner.recovery_confirmed()||f.task.state()!=State::RECOVER);
    const auto o=native.update(s,sp,dt);ASSERT_TRUE(o);
    controls<<"recovery,"<<native_count<<','<<dt<<",29.43";
    for(const auto &v:{s.position_ned_m,s.velocity_ned_mps,s.acceleration_ned_mps2}){for(int j=0;j<3;++j){controls<<','<<v[j];}}
    controls<<','<<s.orientation_body_to_ned.w()<<','<<s.orientation_body_to_ned.x()<<','<<s.orientation_body_to_ned.y()<<','<<s.orientation_body_to_ned.z();
    for(const auto v:sp.position){controls<<','<<v;}for(const auto v:sp.velocity){controls<<','<<v;}for(const auto v:sp.acceleration){controls<<','<<v;}
    controls<<','<<sp.yaw<<','<<sp.yawspeed<<','<<o->local.vx<<','<<o->local.vy<<','<<o->local.vz;
    for(const auto v:o->local.acceleration){controls<<','<<v;}for(const auto v:o->local.thrust){controls<<','<<v;}for(const auto v:o->attitude.q_d){controls<<','<<v;}
    for(int j=0;j<3;++j){controls<<','<<o->body_rate_frd_radps[j];}controls<<','<<o->collective_thrust_n<<','<<o->attitude.thrust_body[2]<<'\n';
    TerminalNominalControl u{o->collective_thrust_n,o->body_rate_frd_radps};adopt(u,"NATIVE_POSITION");++native_count;
    reference=Eigen::Quaterniond(o->attitude.q_d[0],o->attitude.q_d[1],o->attitude.q_d[2],o->attitude.q_d[3]);reference.normalize();
    events<<"{\"kind\":\"NATIVE_COMPUTE\",\"time\":"<<t<<",\"dt\":"<<dt<<",\"wall_s\":"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()<<"}\n";
  };
  // 以0.72对齐下一原50ms网格；保持RECOVER并调用原watchdog，不提前ACK。
  for(int j=0;j<16&&t<1000.95&&!recovery_end;++j){f.refresh(t,true);auto ignored=input(scene,x,previous,4,f.task.generation());
    const auto r=f.task.evaluate(ignored,f.owner,f.at(t));ASSERT_EQ(r.state,State::RECOVER);ASSERT_FALSE(r.command);ASSERT_FALSE(r.evidence);event("RECOVERY_WATCHDOG",t);
    const double end=j<10?1000.22+.05*(j+1):(j==10?1000.75:1000.75+.05*(j-10));native_step(j==10?.03:.05);advance_to(end,"NATIVE_RECOVERY");
    if(path_ok&&failure_state.position_com_ned_m.z()-x.position_com_ned_m.z()>=.05&&x.velocity_com_ned_mps.z()<0){recovery_end=t;}
  }
  EXPECT_TRUE(recovery_end.has_value())<<"actual recovery not completed under original budget";
  if(recovery_end){
    const int first_cycle=static_cast<int>(std::ceil((t-1000)/.05-1e-8));const double first_time=1000+.05*first_cycle;
    const double ack=first_time-.001;
    if(ack<=t){native_step(.05);advance_to(first_time+.049,"NATIVE_RECOVERY_ALIGNMENT");}
    else{advance_to(ack,"NATIVE_RECOVERY_ALIGNMENT");}
    f.refresh(t,true);ASSERT_TRUE(f.task.acknowledge_recovery(f.owner,f.at(t)));ack_time=t;event("ACTUAL_RECOVERY_ACK",t);
    const int start=static_cast<int>(std::llround((t+.001-1000)/.05));advance_to(1000+.05*start,"NATIVE_RECOVERY_ALIGNMENT");
    replanned_T=1000+.05*start+1;ASSERT_LT(*replanned_T,1002);
    for(int k=start;k<=40;++k){const double now=1000+.05*k;ASSERT_DOUBLE_EQ(t,now);
      const bool position=f.owner.state()!=RuntimeControlOwnershipState::HANDOVER_REQUESTED&&
        f.owner.state()!=RuntimeControlOwnershipState::HANDOVER_CONFIRMED&&f.owner.state()!=RuntimeControlOwnershipState::TERMINAL_CONTROL;
      f.refresh(now,position);if(position){f.freeze(previous,now,reference);}const auto r=tick(k,false,false);
      if(r.state==State::RECOVER||r.state==State::ABORT){ASSERT_FALSE(r.command);ASSERT_FALSE(r.evidence);event("TASK_STOP_NO_DIRECT_ADVANCE",t);break;}
      if(r.command){ASSERT_TRUE(r.evidence);adopt(*r.command,"TERMINAL");++terminal_count;++replanned_commands;}
      else{native_step(.05);}advance_to(1000+.05*(k+1),r.command?"REPLANNED_TERMINAL":"NATIVE_WAIT");
      if(f.owner.state()==RuntimeControlOwnershipState::HANDOVER_REQUESTED){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(now+.001)));}
    }
  }else{
    auto ignored=input(scene,x,previous,4,f.task.generation());const auto r=f.task.evaluate(ignored,f.owner,f.at(1001.001));
    EXPECT_EQ(r.state,State::ABORT);EXPECT_FALSE(r.command);event("RECOVERY_TIMEOUT_NO_DIRECT_ADVANCE",1001.001);
  }
  TerminalContinuousEvaluation final;ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,previous,previous,c.model,c.deck,t-1000,&final));
  auto summary=fresh("summary.json");summary<<"{\"physical\":";array(summary,TerminalNominalModel::pack_parameters(c.model));summary<<",\"initial\":";array(summary,TerminalNominalModel::pack_state(c.initial_state));
  summary<<",\"failure_state\":";array(summary,TerminalNominalModel::pack_state(failure_state));summary<<",\"failure_control\":";array(summary,TerminalNominalModel::pack_control(failure_control));
  summary<<",\"gap_end\":";array(summary,TerminalNominalModel::pack_state(gap_end));summary<<",\"final\":";array(summary,TerminalNominalModel::pack_state(x));
  summary<<",\"end_time\":"<<t<<",\"steps\":"<<steps<<",\"native_commands\":"<<native_count<<",\"terminal_commands\":"<<terminal_count<<",\"path_min\":"<<path_min
    <<",\"interval_min\":"<<interval_min<<",\"exact_error\":"<<zoh_error<<",\"failed_direct_advances\":"<<failed_direct_advances<<",\"recovery_end\":";
  if(recovery_end){summary<<*recovery_end;}else{summary<<"null";}summary<<",\"ack_time\":";if(ack_time){summary<<*ack_time;}else{summary<<"null";}
  summary<<",\"replanned_T\":";if(replanned_T){summary<<*replanned_T;}else{summary<<"null";}
  summary<<",\"state\":"<<static_cast<int>(f.task.state())<<",\"complete_times\":";array(summary,complete_times);
  summary<<",\"final_path\":";array(summary,final.path_margins);summary<<",\"final_terminal\":";array(summary,final.terminal_margins);
  summary<<",\"scene\":"<<static_cast<int>(scene)<<",\"deck_config\":["<<static_cast<int>(c.deck.motion)<<',';
  array(summary,c.deck.origin_ned_m);summary<<',';array(summary,c.deck.translation_velocity_ned_mps);summary<<',';
  array(summary,std::array<double,9>{c.deck.heave_amplitude_m,c.deck.heave_angular_frequency_radps,c.deck.heave_phase_rad,
    c.deck.roll_amplitude_rad,c.deck.roll_angular_frequency_radps,c.deck.roll_phase_rad,
    c.deck.pitch_amplitude_rad,c.deck.pitch_angular_frequency_radps,c.deck.pitch_phase_rad});
  summary<<"],\"actual_touchdown\":false,\"landing_success\":null,\"runtime\":false,\"real_H_s\":0,\"gap_modeled\":true}\n";
  auto transitions=fresh("owner_transitions.jsonl");for(const auto &v:f.owner.transitions()){transitions<<"{\"time\":"<<v.clock.now_s<<",\"sequence\":"<<v.clock.event_sequence<<",\"epoch\":"<<v.clock.epoch<<",\"from\":"<<static_cast<int>(v.from)<<",\"to\":"<<static_cast<int>(v.to)<<",\"accepted\":"<<(v.accepted?"true":"false")<<",\"reason\":"<<std::quoted(v.reason)<<"}\n";}
  EXPECT_GE(path_min,-1e-8);EXPECT_GT(interval_min,0);EXPECT_LE(zoh_error,1e-10);EXPECT_EQ(failed_direct_advances,0);
  // 独立集成验收要求真正重新COMMIT并采用terminal命令；无窗口不能伪造成功。
  EXPECT_GT(replanned_commands,0)<<"continuous recovery completed but no accepted recommit";
  if(require_full_T){ASSERT_TRUE(replanned_T);EXPECT_NEAR(t,*replanned_T,1e-10);EXPECT_EQ(replanned_commands,18);
    EXPECT_GE(*std::min_element(final.terminal_margins.begin(),final.terminal_margins.end()),-1e-8);}
}
TEST(ContactRecovery, ContinuousOriginalFailureGapNativeRecoveryAndReplanning)
{
  continuous_recovery(kScene);
}
}
}
