// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "contact_window_test_fixture.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
using namespace window_test;
using State=ContactWindowState;
enum class Protocol {FINITE, EMPTY, OMITTED, MANUAL, SOURCE, EXHAUSTED};
template<class T> void array(std::ostream &o,const T &v)
{ o<<'[';for(int i=0;i<v.size();++i){if(i){o<<',';}o<<v[i];}o<<']'; }
std::ofstream fresh(const std::string &name)
{if(std::filesystem::exists(name)){throw std::runtime_error("refuse existing evidence: "+name);}return std::ofstream(name);}
void metrics(std::ostream &o,const TerminalContinuousEvaluation &v)
{
  o<<"{\"path\":";array(o,v.path_margins);o<<",\"terminal\":";array(o,v.terminal_margins);
  o<<",\"gap\":";array(o,v.gap_m);o<<",\"normal_speed\":";array(o,v.normal_speed_mps);
  o<<",\"tangential_speed\":";array(o,v.tangential_speed_mps);o<<",\"ep\":";array(o,v.position_error_deck_m);
  o<<",\"ev\":";array(o,v.velocity_error_deck_mps);o<<",\"eR\":";array(o,v.attitude_error_rad);
  o<<",\"ew\":";array(o,v.angular_rate_error_deck_radps);
  o<<",\"smooth\":["<<v.smooth_impulse_ns<<','<<v.smooth_energy_j<<','<<v.smooth_separating_speed_mps<<']';
  o<<",\"raw\":["<<v.raw_impulse_ns<<','<<v.raw_energy_j<<','<<v.raw_separating_speed_mps<<"]}";
}
void snapshot(const std::string &name,const TerminalSolveRequest &request,const TerminalSolveResult *result)
{
  terminal_nmpc_replay::Snapshot s;s.request=request;s.initialization_available=false;
  if(std::filesystem::exists(name+"_request.json")){throw std::runtime_error("refuse existing request");}
  terminal_nmpc_replay::write_snapshot_json(name+"_request.json",s);
  if(result){if(std::filesystem::exists(name+"_result.json")){throw std::runtime_error("refuse existing result");}
    terminal_nmpc_replay::write_result_json(name+"_result.json",*result);}
}
void source(const std::string &name,const ContactWindowInput &in)
{
  auto o=fresh(name+"_source.json");o<<std::setprecision(17);const auto &p=in.forecast.packet;
  o<<"{\"origin\":"<<p.origin_time_s<<",\"sequence\":"<<p.sequence<<",\"generation\":"<<in.forecast.initial.expected_generation<<
    ",\"tail_ood\":"<<(p.tail_or_ood?"true":"false")<<",\"id\":"<<std::quoted(p.artifact_id)<<",\"points\":[";
  for(std::size_t k=0;k<p.points.size();++k){if(k){o<<',';}const auto &a=p.points[k];const auto &m=a.mean;
    Eigen::Matrix<double,19,1> v;v<<p.origin_time_s+m.relative_time_s,m.relative_time_s,m.position_ned_m,m.velocity_ned_mps,
      m.orientation_deck_to_ned.w(),m.orientation_deck_to_ned.x(),m.orientation_deck_to_ned.y(),m.orientation_deck_to_ned.z(),
      m.angular_velocity_ned_radps,a.error.position_ned_m,a.error.velocity_ned_mps,a.error.orientation_rad,a.error.angular_velocity_ned_radps;array(o,v);}
  o<<"]}\n";
}
// 仅独立STATIC post-feedback检查点；控制不裁剪，不是terminal失败fallback或PX4position loop。
std::optional<TerminalNominalControl> recovery_control(const TerminalNominalState &x,
  const TerminalNominalParameters &p,double target)
{
  if(!TerminalNominalModel::validate_state(x)||!TerminalNominalModel::validate_parameters(p)||!std::isfinite(target)||
    Eigen::AngleAxisd(x.orientation_body_frd_to_ned).angle()>.02){return std::nullopt;}
  TerminalNominalControl u;u.collective_thrust_n=p.mass_kg*(p.gravity_mps2+4*(x.position_com_ned_m.z()-target)+3*x.velocity_com_ned_mps.z());
  if(!std::isfinite(u.collective_thrust_n)||u.collective_thrust_n<0||u.collective_thrust_n>30){return std::nullopt;}
  return u;
}
void episode(const std::string &name,TerminalOfflineScenarioId scene,Protocol protocol)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(scene);Harness f;auto x=c.initial_state,checkpoint=x;
  auto previous=c.initial_previous_control;auto reference=x.orientation_body_frd_to_ned;
  auto trace=fresh(name+"_trace.jsonl");trace<<std::setprecision(17);
  int executed=0,commands=0,recovery_steps=0;double path_min=INFINITY,interval_min=INFINITY,exact_error=0,last_time=1000;
  bool audit_bound=false;std::string stopped;
  const auto advance=[&](const TerminalNominalControl &u,double now) {
      auto current=x;TerminalNominalState exact;EXPECT_TRUE(TerminalContinuousPlant::exact_zoh(x,u,c.model,.05,&exact));
      double pm=INFINITY,im=INFINITY;
      for(int j=0;j<10;++j){TerminalContinuousEvaluation v;TerminalNominalState next;std::array<double,20> lower;
        EXPECT_TRUE(TerminalContinuousPlant::evaluate(current,u,previous,c.model,c.deck,now-1000+.005*j,&v));
        pm=std::min(pm,*std::min_element(v.path_margins.begin(),v.path_margins.end()));
        EXPECT_TRUE(TerminalContinuousPlant::step(current,u,c.model,.005,&next));
        EXPECT_TRUE(TerminalContinuousPlant::interval_lower_bounds(current,next,u,c.model,c.deck,now-1000+.005*j,.005,&lower));
        im=std::min(im,*std::min_element(lower.begin(),lower.end()));current=next;}
      exact_error=std::max(exact_error,(TerminalNominalModel::pack_state(current)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff());
      path_min=std::min(path_min,pm);interval_min=std::min(interval_min,im);
      trace<<",\"applied\":";array(trace,TerminalNominalModel::pack_control(u));trace<<",\"x_after\":";array(trace,TerminalNominalModel::pack_state(current));
      trace<<",\"path_min\":"<<pm<<",\"interval_min\":"<<im<<"}\n";
      const auto w=u.body_rate_sp_frd_radps;const double angle=.05*w.norm();
      if(angle>0){reference=reference*Eigen::Quaterniond(Eigen::AngleAxisd(angle,w.normalized()));reference.normalize();}
      x=current;previous=u;last_time=now+.05;++executed;
    };
  for(int cycle=0;cycle<=20;++cycle){const double now=1000+.05*cycle;
    const bool waiting=protocol==Protocol::EMPTY||protocol==Protocol::OMITTED;
    if(!waiting&&cycle==20&&protocol!=Protocol::EXHAUSTED){break;}
    f.refresh(now,waiting||cycle<2);if(waiting||cycle<2){f.freeze(previous,now,reference);}
    f.ref.quaternion_wxyz={reference.w(),reference.x(),reference.y(),reference.z()};
    auto in=input(scene,x,previous,cycle,f.task.generation());
    if(waiting){in.terminal_times_s.clear();}
    else if(cycle<2){in.terminal_times_s={in.forecast.request.trajectory.epoch_origin_s+in.forecast.request.trajectory.node_times_s[1],1001};}
    else {in.terminal_times_s={in.forecast.request.trajectory.epoch_origin_s+in.forecast.request.trajectory.node_times_s.back()};}
    if(protocol==Protocol::OMITTED&&cycle==0){
      // 只供独立missed标签；audit实例不向task传递witness或控制。
      ContactTerminalCandidate audit(synthetic_epoch());auto a=in.forecast;a.terminal_interval_begin_s=1001;
      a.request.fixed_terminal_time_s=1001;a.request.request_sequence=1;
      const auto e=audit.evaluate(a);ASSERT_EQ(e.status,ContactTerminalStatus::kBound)<<e.reason;
      const auto *v=audit.view({a.initial,1001,a.thrust_error_n,a.rate_error_radps,1});ASSERT_NE(v,nullptr);
      snapshot(name+"_missed_audit",v->request,&v->solve);
      auto coverage=fresh(name+"_missed_coverage.json");coverage<<std::setprecision(17)<<"{\"status\":"<<static_cast<int>(e.status)<<",\"path_lower\":";
      array(coverage,v->rollout.coverage.path_lower);coverage<<",\"terminal_lower\":";array(coverage,v->rollout.coverage.terminal_lower);coverage<<"}\n";audit_bound=true;
    }
    if(protocol==Protocol::SOURCE&&cycle==4){in.forecast.packet.tail_or_ood=true;}
    if(protocol==Protocol::MANUAL&&cycle==4){f.task.abort("registered manual abort",f.owner,f.at(now));}
    const auto before=f.task.state();const auto owner_before=f.owner.state();const auto generation=f.task.generation();
    const auto r=f.tick(in);ASSERT_LE(f.complete_wall_s,1.0);source(name+"_tick_"+std::to_string(cycle),in);
    trace<<"{\"kind\":\"TASK\",\"cycle\":"<<cycle<<",\"time\":"<<now<<",\"state_before\":"<<static_cast<int>(before)<<
      ",\"state\":"<<static_cast<int>(r.state)<<",\"owner_before\":"<<static_cast<int>(owner_before)<<",\"owner\":"<<static_cast<int>(f.owner.state())<<
      ",\"mode\":"<<static_cast<int>(f.owner.observed_mode())<<",\"eligible\":"<<(f.owner.terminal_output_eligible()?"true":"false")<<
      ",\"intent\":"<<static_cast<int>(r.intent)<<",\"generation_before\":"<<generation<<",\"generation\":"<<f.task.generation()<<
      ",\"reason\":"<<std::quoted(r.reason)<<",\"T\":";if(r.terminal_time_s){trace<<*r.terminal_time_s;}else{trace<<"null";}
    trace<<",\"elapsed_s\":"<<r.elapsed_s<<",\"complete_wall_s\":"<<f.complete_wall_s<<",\"x_before\":";array(trace,TerminalNominalModel::pack_state(x));
    trace<<",\"previous\":";array(trace,TerminalNominalModel::pack_control(previous));trace<<",\"command\":";
    if(r.command){array(trace,TerminalNominalModel::pack_control(*r.command));}else{trace<<"null";}
    trace<<",\"offered\":";array(trace,in.terminal_times_s);trace<<",\"attempts\":[";
    for(std::size_t j=0;j<r.attempts.size();++j){if(j){trace<<',';}const auto &a=r.attempts[j];
      trace<<"{\"T\":"<<a.terminal_time_s<<",\"sequence\":"<<a.request_sequence<<",\"status\":"<<static_cast<int>(a.evaluation.status)<<'}';
      auto request=in.forecast.request;request.fixed_terminal_time_s=a.terminal_time_s;request.request_sequence=a.request_sequence;
      const auto *result=r.evidence&&r.evidence->request.request_sequence==a.request_sequence?&r.evidence->solve:
        a.diagnostics?&*a.diagnostics:nullptr;
      snapshot(name+"_tick_"+std::to_string(cycle)+"_attempt_"+std::to_string(j),request,result);
    }
    trace<<']';if(r.evidence){trace<<",\"path_lower\":";array(trace,r.evidence->rollout.coverage.path_lower);
      trace<<",\"terminal_lower\":";array(trace,r.evidence->rollout.coverage.terminal_lower);}
    if(r.state==State::RECOVER||r.state==State::ABORT){ASSERT_FALSE(r.command);ASSERT_FALSE(r.evidence);ASSERT_FALSE(f.owner.terminal_output_eligible());
      checkpoint=x;stopped=r.reason;trace<<",\"plant_kind\":\"NONE\",\"x_after\":null}\n";break;}
    if(r.command){++commands;ASSERT_TRUE(r.evidence);ASSERT_EQ(r.state,State::COMMIT);}
    else {ASSERT_TRUE(waiting||cycle<2);ASSERT_EQ(f.owner.observed_mode(),ObservedPx4ControlMode::POSITION);}
    trace<<",\"plant_kind\":"<<std::quoted(r.command?"TERMINAL":"INDEPENDENT_APPROACH_HOLD");
    advance(r.command?*r.command:previous,now);
    if(!waiting&&cycle==1){ASSERT_TRUE(f.owner.record_request_result({f.owner.request_generation(),ControlModeRequestResult::ACCEPTED},f.at(now+.001)));}
  }
  if(protocol==Protocol::SOURCE){
    ASSERT_EQ(f.task.state(),State::RECOVER);ASSERT_EQ(executed,4);ASSERT_EQ(commands,2);
    f.refresh(1000.201,false);ASSERT_TRUE(f.owner.begin_recovery(f.at(1000.202)));
    ASSERT_EQ(f.owner.intent(),OfflineControlIntent::REQUEST_POSITION);ASSERT_FALSE(f.owner.recovery_confirmed());
    f.refresh(1000.21,true);ASSERT_TRUE(f.owner.recovery_confirmed());ASSERT_EQ(f.task.state(),State::RECOVER);
    ASSERT_TRUE(f.task.acknowledge_recovery(f.owner,f.at(1000.211)));ASSERT_EQ(f.task.state(),State::WAIT);
    auto handshake=fresh(name+"_recovery_handshake.json");handshake<<std::setprecision(17)<<
      "{\"failure_time\":1000.2,\"request_time\":1000.202,\"feedback_sample_time\":"<<(1000.21-.001)<<",\"feedback_receive_time\":1000.21,"<<
      "\"ack_time\":1000.211,\"motion_start\":1000.22,\"handover_gap_modeled\":false,\"initial_checkpoint\":";
    array(handshake,TerminalNominalModel::pack_state(checkpoint));handshake<<",\"owner_transitions\":[";
    bool comma=false;for(const auto &t:f.owner.transitions()){if(t.clock.now_s<1000.2){continue;}if(comma){handshake<<',';}comma=true;
      handshake<<"{\"time\":"<<t.clock.now_s<<",\"sequence\":"<<t.clock.event_sequence<<",\"epoch\":"<<t.clock.epoch<<
        ",\"from\":"<<static_cast<int>(t.from)<<",\"to\":"<<static_cast<int>(t.to)<<",\"generation\":"<<t.request_generation<<
        ",\"mode\":"<<static_cast<int>(t.observed_mode)<<",\"intent\":"<<static_cast<int>(t.intent)<<
        ",\"accepted\":"<<(t.accepted?"true":"false")<<",\"eligible\":"<<(t.terminal_output_eligible?"true":"false")<<",\"reason\":"<<std::quoted(t.reason)<<'}';}
    handshake<<"]}\n";
    for(int j=0;j<20;++j){const double now=1000.22+.05*j;f.refresh(now,true);
      ASSERT_EQ(f.owner.observed_mode(),ObservedPx4ControlMode::POSITION);ASSERT_FALSE(f.owner.terminal_output_eligible());
      const auto u=recovery_control(x,c.model,-.35);ASSERT_TRUE(u);
      trace<<"{\"kind\":\"RECOVERY_CHECKPOINT\",\"cycle\":"<<j<<",\"time\":"<<now<<
        ",\"mode\":1,\"eligible\":false,\"command\":null,\"plant_kind\":\"INDEPENDENT_RECOVERY_PD\",\"target_z\":-0.35,\"x_before\":";
      array(trace,TerminalNominalModel::pack_state(x));trace<<",\"previous\":";array(trace,TerminalNominalModel::pack_control(previous));
      advance(*u,now);++recovery_steps;
    }
    EXPECT_GE(checkpoint.position_com_ned_m.z()-x.position_com_ned_m.z(),.05);
  }
  TerminalContinuousEvaluation actual;ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,previous,previous,c.model,c.deck,last_time-1000,&actual));
  path_min=std::min(path_min,*std::min_element(actual.path_margins.begin(),actual.path_margins.end()));
  auto summary=fresh(name+"_summary.json");summary<<std::setprecision(17)<<"{\"scene\":"<<static_cast<int>(scene)<<",\"protocol\":"<<static_cast<int>(protocol)<<
    ",\"executed\":"<<executed<<",\"terminal_commands\":"<<commands<<",\"recovery_steps\":"<<recovery_steps<<",\"duration_s\":"<<.05*executed<<
    ",\"last_time\":"<<last_time<<",\"stop_reason\":"<<std::quoted(stopped)<<",\"actual_touchdown\":false,\"landing_success\":null,"<<
    "\"actual_contact_inside\":null,\"actual_contact_outside\":null,\"runtime_qualified\":false,\"real_H_s\":0,\"handover_gap_modeled\":false,"<<
    "\"missed_feasible_list_omission\":"<<(audit_bound?1:0)<<",\"path_min\":"<<path_min<<",\"interval_min\":"<<interval_min<<
    ",\"exact_error\":"<<exact_error<<",\"physical\":";array(summary,TerminalNominalModel::pack_parameters(c.model));
  summary<<",\"deck_config\":["<<static_cast<int>(c.deck.motion)<<',';array(summary,c.deck.origin_ned_m);summary<<',';
  array(summary,c.deck.translation_velocity_ned_mps);summary<<','<<c.deck.heave_amplitude_m<<','<<c.deck.heave_angular_frequency_radps<<','<<c.deck.heave_phase_rad<<','<<
    c.deck.roll_amplitude_rad<<','<<c.deck.roll_angular_frequency_radps<<','<<c.deck.roll_phase_rad<<','<<c.deck.pitch_amplitude_rad<<','<<c.deck.pitch_angular_frequency_radps<<','<<c.deck.pitch_phase_rad<<']';
  summary<<",\"actual_state\":";array(summary,TerminalNominalModel::pack_state(x));summary<<",\"actual\":";metrics(summary,actual);summary<<"}\n";
  EXPECT_GE(path_min,-1e-8);EXPECT_GT(interval_min,0);EXPECT_LE(exact_error,1e-10);
  if(protocol==Protocol::FINITE||protocol==Protocol::EXHAUSTED){EXPECT_EQ(executed,20);EXPECT_EQ(commands,18);
    EXPECT_GE(*std::min_element(actual.terminal_margins.begin(),actual.terminal_margins.end()),-1e-8);}
  if(protocol==Protocol::EMPTY||protocol==Protocol::OMITTED){EXPECT_EQ(executed,10);EXPECT_EQ(commands,0);EXPECT_EQ(f.task.state(),State::RECOVER);}
  if(protocol==Protocol::MANUAL){EXPECT_EQ(executed,4);EXPECT_EQ(commands,2);EXPECT_EQ(f.task.state(),State::ABORT);}
  if(protocol==Protocol::EXHAUSTED){EXPECT_EQ(f.task.state(),State::RECOVER);}
}
TEST(ContactWindowProtocol, FiveOriginalScenesSelectEarliestFeasibleTAndExecuteWholePeriod)
{for(int i=0;i<5;++i){episode("finite_"+std::to_string(i),static_cast<TerminalOfflineScenarioId>(i),Protocol::FINITE);}}
TEST(ContactWindowProtocol, EmptySetStopsAtFiniteWaitBudgetWithNoFailureAdvance)
{episode("empty_wait",TerminalOfflineScenarioId::kStatic,Protocol::EMPTY);}
TEST(ContactWindowProtocol, OmittedFeasibleCandidateIsAnActualIndependentMissedOpportunity)
{episode("omitted",TerminalOfflineScenarioId::kStatic,Protocol::OMITTED);}
TEST(ContactWindowProtocol, ManualAbortStopsActiveTaskAndPlant)
{episode("manual",TerminalOfflineScenarioId::kStatic,Protocol::MANUAL);}
TEST(ContactWindowProtocol, SourceFailureStopsThenIndependentCheckpointRecoveryActuallyClimbs)
{episode("source_recovery",TerminalOfflineScenarioId::kStatic,Protocol::SOURCE);}
TEST(ContactWindowProtocol, ExhaustedPlannedTWithPositiveGapDoesNotDeclareTouchdown)
{episode("exhausted",TerminalOfflineScenarioId::kStatic,Protocol::EXHAUSTED);}
TEST(ContactWindowProtocol, IndependentRecoveryRejectsInvalidAndOutOfDomainInputs)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  EXPECT_TRUE(recovery_control(c.initial_state,c.model,-.35));
  auto x=c.initial_state;x.position_com_ned_m.z()=NAN;EXPECT_FALSE(recovery_control(x,c.model,-.35));
  x=c.initial_state;x.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(.021,Eigen::Vector3d::UnitX()));
  EXPECT_FALSE(recovery_control(x,c.model,-.35));EXPECT_FALSE(recovery_control(c.initial_state,c.model,NAN));
  EXPECT_FALSE(recovery_control(c.initial_state,c.model,-10));auto p=c.model;p.mass_kg=-1;
  EXPECT_FALSE(recovery_control(c.initial_state,p,-.35));
}
}
}
