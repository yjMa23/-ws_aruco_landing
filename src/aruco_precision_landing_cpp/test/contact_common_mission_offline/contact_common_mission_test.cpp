// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_baseline_vertical_offline/frozen_baseline_vertical_task_test.cpp"
#include "contact_window_test_fixture.hpp"
#include "common_period_recording.hpp"
#include <memory>
#include <functional>
#ifdef CONTACT_COMMON_SLEW_RECOVERY
#include "../contact_slew_recovery_offline/slew_recovery_control.hpp"
#endif
#ifdef CONTACT_COMMON_GENERATE_OPPORTUNITIES
#include "../contact_general_window_offline/general_opportunity_input.hpp"
#endif

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kCommonTerminal = 1014.65;
#ifdef CONTACT_COMMON_COMPACT_SUCCESS_EXPORT
constexpr bool kCompactSuccessExport = true;
#else
constexpr bool kCompactSuccessExport = false;
#endif
#ifdef CONTACT_COMMON_BOUNDED_SEARCH
constexpr bool kBoundedCommonSearch = true;
#else
constexpr bool kBoundedCommonSearch = false;
#endif
#ifdef CONTACT_COMMON_DEFER_TRACE_EXPORT
constexpr bool kDeferTraceExport = true;
#else
constexpr bool kDeferTraceExport = false;
#endif
#ifdef CONTACT_COMMON_REFRESH_HANDOVER_ANCHOR
constexpr bool kFreshHandoverAnchor = true;
#else
constexpr bool kFreshHandoverAnchor = false;
#endif
#ifdef CONTACT_COMMON_CONTINUE_AFTER_RECOVERY
constexpr bool kContinueAfterRecovery = true;
#else
constexpr bool kContinueAfterRecovery = false;
#endif
#ifdef CONTACT_COMMON_DELAYED_REENTRY
constexpr bool kDelayedReentry = true;
#else
constexpr bool kDelayedReentry = false;
#endif
/** @brief 测试内拥有原请求/诊断的深复制；只供退出后的证据导出，无控制或plant引用。 */
struct RecordedTerminalTrace
{
  std::string stem;
  terminal_nmpc_replay::Snapshot snapshot;
  TerminalSolveResult result;
  bool bound{false};  // raw0不足以说明外门Bound；失败导出始终保持完整。
};
/** @brief 只裁剪获准成功副本的重复矩阵；失败attempt及原对象、轨迹/lower/耗时不变。 */
TerminalSolveResult compact_success_trace(const RecordedTerminalTrace & trace)
{
  auto result = trace.result;
  if (!trace.bound) {return result;}
  for (auto & attempt : result.attempts) {
    if (attempt.raw_status != 0) {continue;}
    attempt.cached_linearization = {}; attempt.cached_linearization.active_steps = attempt.active_steps;
    for (auto & event : attempt.curvature_events) {
      event.hessian_before.clear(); event.hessian_after.clear();
      event.dynamics_a.clear(); event.dynamics_b.clear();
      event.reduced_before.clear(); event.reduced_after.clear();
    }
  }
  return result;
}
template<class V> void emit(std::ostream & f, const V & v)
{f << '['; for (int j = 0; j < static_cast<int>(v.size()); ++j) {if (j) {f << ',';} f << v[j];} f << ']';}
void emit_metrics(std::ostream & f, const TerminalContinuousEvaluation & e)
{
  f << "{\"path\":"; emit(f, e.path_margins); f << ",\"terminal\":"; emit(f, e.terminal_margins);
  f << ",\"gap\":"; emit(f, e.gap_m); f << ",\"normal\":"; emit(f, e.normal_speed_mps);
  f << ",\"tangent\":"; emit(f, e.tangential_speed_mps); f << ",\"ep\":"; emit(f, e.position_error_deck_m);
  f << ",\"ev\":"; emit(f, e.velocity_error_deck_mps); f << ",\"eR\":"; emit(f, e.attitude_error_rad);
  f << ",\"ew\":"; emit(f, e.angular_rate_error_deck_radps); f << ",\"smooth\":";
  emit(f, std::array<double,3>{e.smooth_impulse_ns,e.smooth_energy_j,e.smooth_separating_speed_mps}); f << '}';
}
void common_source_file(int scene, int cycle, const ContactWindowInput & in)
{
  auto f = fresh("common_scene_"+std::to_string(scene)+"_tick_"+std::to_string(cycle)+".json");
  const auto & p = in.forecast.packet;
  f << "{\"scene\":" << scene << ",\"cycle\":" << cycle << ",\"origin\":" << p.origin_time_s << ",\"sequence\":" << p.sequence
    << ",\"physical\":"; emit(f, TerminalNominalModel::pack_parameters(in.forecast.request.parameters)); f << ",\"points\":[";
  for (std::size_t j = 0; j < p.points.size(); ++j) {
    if (j) {f << ',';} const auto & a = p.points[j]; const auto & m = a.mean;
    Eigen::Matrix<double,19,1> row; row << p.origin_time_s+m.relative_time_s,m.relative_time_s,m.position_ned_m,m.velocity_ned_mps,
      m.orientation_deck_to_ned.w(),m.orientation_deck_to_ned.x(),m.orientation_deck_to_ned.y(),m.orientation_deck_to_ned.z(),
      m.angular_velocity_ned_radps,a.error.position_ned_m,a.error.velocity_ned_mps,a.error.orientation_rad,a.error.angular_velocity_ned_radps;
    emit(f,row);
  }
  f << "]}\n";
}
FrozenVerticalInput common_feedback(const ContactWindowInput & data, const TerminalNominalState & x,
  const TerminalNominalControl & previous, int cycle)
{
  auto in = vertical_input(cycle); const auto & d = data.forecast.request.trajectory.nodes.front();
  auto & e = *in.horizontal.tracking.estimated_state; e.position_ned = d.position_ned_m; e.velocity_ned = d.velocity_ned_mps;
  e.sample_time_s = data.forecast.request.request_time_s;
  const auto & p = data.forecast.request.parameters;
  RigidPointKinematics g{x.position_com_ned_m,x.velocity_com_ned_mps,
    p.gravity_mps2*Eigen::Vector3d::UnitZ()-previous.collective_thrust_n/p.mass_kg*(x.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ())};
  const auto b = shift_rigid_body_point(g,x.orientation_body_frd_to_ned,previous.body_rate_sp_frd_radps,
    Eigen::Vector3d::Zero(),-p.r_bg_body_m);
  if (!b) {throw std::runtime_error("common body feedback conversion failed");}
  in.body = {b->position_ned_m,b->velocity_ned_mps,b->acceleration_ned_mps2,x.orientation_body_frd_to_ned};
  const auto q = d.orientation_deck_up_to_ned*Eigen::Quaterniond(0.,1.,0.,0.);
  in.deck_roll_rad = std::atan2(2*(q.w()*q.x()+q.y()*q.z()),1-2*(q.x()*q.x()+q.y()*q.y()));
  in.deck_pitch_rad = std::asin(std::clamp(2*(q.w()*q.y()-q.z()*q.x()),-1.,1.));
  in.deck_vertical_velocity_ned_mps = d.velocity_ned_mps.z(); DeckMotionPrediction prediction;
  for (int j = 0; j <= 20; ++j) {
    DeckMotionPredictionPoint a; a.relative_time_s = j*.05;
    a.position_ned_m = data.forecast.request.trajectory.nodes[j].position_ned_m-b->position_ned_m; prediction.points.push_back(a);
  }
  in.horizontal.prediction = prediction; return in;
}

/**
 * @brief 共同5m视觉后任务：执行冻结基线或原Rule接近后的窗口/NMPC与独立恢复。
 * @param scene 六个原known-synthetic运动；method0..2基线，3full，4uncertainty，5CP，6PRED，7ATT。
 * @param common 同scene/clock只生成一次的immutable共同源，不含实际plant评价反馈。
 * @param purpose/proof 显式离线预测域及loader已验证proof；旧调用保持known-synthetic域。
 * @param source_epoch 观测源真实epoch；0保留原scenario epoch。
 * @param feedback_source 观测适配器；空时保留原反馈，不用于独立plant/deck评价。
 * @note 失败API零plant；仅本独立执行器采用唯一命令/推进实际状态；碰撞trial不提交。
 */
void common_mission(int scene, int method, const std::vector<ContactWindowInput> & common, int recommit_mode = 0,
  ContactPredictionPurpose purpose = ContactPredictionPurpose::kOfflineKnownSynthetic,
  std::string expected_proof = {}, std::uint64_t source_epoch = 0,
  std::function<FrozenVerticalInput(const ContactWindowInput &, const TerminalNominalState &,
    const TerminalNominalControl &, int)> feedback_source = {})
{
  auto c = TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(scene));
  if (source_epoch != 0) {c.epoch = source_epoch;}
  const bool observed_source = contact_prediction_uses_simulation_source(purpose);
  const auto feedback = [&](const ContactWindowInput & data, const TerminalNominalState & state,
      const TerminalNominalControl & previous, int cycle) {
      return feedback_source ? feedback_source(data,state,previous,cycle) : common_feedback(data,state,previous,cycle);
    };
  const bool continued = kContinueAfterRecovery && recommit_mode != 0;
  const std::string name = (continued ? "recommit_"+std::to_string(recommit_mode)+"_" : "")+
    "method_"+std::to_string(method)+"_scene_"+std::to_string(scene);
  const bool proposed = method >= 3;
  FrozenBaselineVerticalTask approach(proposed ? kModes[0] : kModes[method],true,!proposed);
  NativePositionRateAdapter native(kScale); RelativeDescentController recovery(frozen_vertical_profiles::descent());
  RuntimeControlOwnershipStateMachine owner(ownership_test::synthetic_limits());
  ContactWindowTask task(c.epoch,{2,.5,.8,1030.,kScale,"EXPLICIT_COMMON_SYNTHETIC_EXECUTION_NOT_PX4"},purpose,expected_proof);
  std::uint64_t sequence = 0, adopted = 1;
  const auto at = [&](double t) {return RuntimeClock{t,c.epoch,++sequence,false};};
  ASSERT_TRUE(owner.start_approach(at(999.99)));
  auto events = fresh(name+"_events.jsonl"), steps = fresh(name+"_steps.jsonl"), controls = fresh(name+"_native.csv");
  std::vector<RecordedTerminalTrace> captured;
  std::vector<std::pair<std::string,terminal_nmpc_replay::Snapshot>> outer_requests;
  controls << "group,step,time,reset,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  TerminalNominalState x; x.position_com_ned_m = {.04,-.025,-5.};
  x.orientation_body_frd_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(.005,Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(-.007,Eigen::Vector3d::UnitY()));
  const auto initial = x; TerminalNominalControl cache{14.715,Eigen::Vector3d::Zero()}, old = cache;
  Eigen::Quaterniond reference = x.orientation_body_frd_to_ned;
  double time = 1000., cache_time = 999.996, ref_origin = cache_time;
  double recovery_start = 0., recovery_z = 0.; int samples = 0, native_count = 0, recovery_count = 0, terminal_count = 0, plan_count = 0;
  int recovery_episodes = 0, recovery_acks = 0;
  std::vector<double> committed_times, capture_end_times;
  std::optional<double> current_terminal;
  unsigned search_offset = 0;
  std::vector<double> previous_offered;
  std::optional<ContactWindowEvaluation> pending_dispatch;
  int pending_cycle = 0;
  bool entered = false, body_feedback = false, active = false, recovering = false, stopped = false, pending_confirmation = false;
  std::string stop = "BUDGET_EXPIRED", producer = "INITIAL_CACHE";
  auto period_start = std::chrono::steady_clock::now();
  double period_time_s = time;
  const auto advance = [&](double end, const std::string & kind) {
    while (time < end && !stopped) {
      const double b = std::min(end,time+.005), dt = b-time;
      TerminalNominalState next, exact; TerminalContinuousEvaluation m;
      ASSERT_TRUE(TerminalContinuousPlant::step(x,cache,c.model,dt,&next));
      ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,cache,c.model,dt,&exact));
      EXPECT_LE((TerminalNominalModel::pack_state(next)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff(),1e-10);
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(next,cache,old,c.model,c.deck,b-1000.,&m));
      if (*std::min_element(m.gap_m.begin(),m.gap_m.end()) <= 0.) {
        auto f = fresh(name+"_boundary_trial.json"); f << "{\"a\":" << time << ",\"b\":" << b << ",\"x\":";
        emit(f,TerminalNominalModel::pack_state(x)); f << ",\"trial\":"; emit(f,TerminalNominalModel::pack_state(next));
        f << ",\"u\":";emit(f,TerminalNominalModel::pack_control(cache)); f << ",\"old\":";emit(f,TerminalNominalModel::pack_control(old));
        f << ",\"metrics\":";emit_metrics(f,m);f << "}\n"; stopped = true; stop = "PRECONTACT_MODEL_LIMIT"; break;
      }
      steps << "{\"a\":" << time << ",\"b\":" << b << ",\"kind\":" << std::quoted(kind)
        << ",\"producer\":" << std::quoted(producer) << ",\"adoption\":" << adopted << ",\"cache_time\":" << cache_time << ",\"x\":";
      emit(steps,TerminalNominalModel::pack_state(x)); steps << ",\"next\":"; emit(steps,TerminalNominalModel::pack_state(next));
      if(continued){steps << ",\"pending_dispatch\":" << bool(pending_dispatch);}
      if(producer=="RECOVERY_GOVERNOR"){
        std::array<double,20> interval;
        ASSERT_TRUE(TerminalContinuousPlant::interval_lower_bounds(x,next,cache,c.model,c.deck,time-1000.,dt,&interval));
        EXPECT_GT(*std::min_element(interval.begin(),interval.end()),0.);
        steps << ",\"geometry_interval\":";emit(steps,interval);
      }
      steps << ",\"u\":";emit(steps,TerminalNominalModel::pack_control(cache)); steps << ",\"old\":";emit(steps,TerminalNominalModel::pack_control(old));
      steps << ",\"metrics\":";emit_metrics(steps,m);steps << "}\n";
      x = next; time = b; ++samples;
      if ((producer == "TERMINAL" || producer == "RECOVERY_GOVERNOR" || pending_dispatch) && cache.body_rate_sp_frd_radps.norm()>0.) {
        const auto w = cache.body_rate_sp_frd_radps;
        reference *= Eigen::Quaterniond(Eigen::AngleAxisd(dt*w.norm(),w.normalized())); reference.normalize();
      }
    }
    old = cache;
  };
  const auto adopt = [&](const TerminalNominalControl & u, const std::string & by) {
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-period_start).count();
    if (elapsed>.05) {
      if (kDeferTraceExport) {
        events << "{\"kind\":\"ADOPTION_DEADLINE_REJECTED\",\"time\":" << time << ",\"period_time\":" << period_time_s
          << ",\"elapsed\":" << elapsed << ",\"producer\":" << std::quoted(by) << "}\n";
      }
      task.abort("complete common API adoption deadline",owner,at(time));
      stopped=true;stop="COMPLETE_API_DEADLINE_REJECTED";return;
    }
    events << "{\"kind\":\"ADOPT\",\"time\":" << time << ",\"sequence\":" << adopted+1 << ",\"producer\":" << std::quoted(by)
      << ",\"previous\":";emit(events,TerminalNominalModel::pack_control(cache));events << ",\"u\":";emit(events,TerminalNominalModel::pack_control(u));events << "}\n";
    old = cache; cache = u; cache_time = time; producer = by; ref_origin = time; ++adopted;
  };
  const auto native_command = [&](const NativeExecutionState & measured, const trajectory_setpoint_s & sp, double dt, bool reset) {
    if (reset) {native.reset();}
    const auto result = native.update(measured,sp,dt);
    if (!result) {stopped = true;stop = "NATIVE_NO_COMMAND";return;}
    controls << name << ',' << native_count+recovery_count << ',' << time << ',' << reset << ',' << dt << ',' << kScale;
    values(controls,measured.position_ned_m);values(controls,measured.velocity_ned_mps);values(controls,measured.acceleration_ned_mps2);
    const auto & q = measured.orientation_body_to_ned;controls << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
    values(controls,sp.position);values(controls,sp.velocity);values(controls,sp.acceleration);controls << ',' << sp.yaw << ',' << sp.yawspeed;
    controls << ',' << result->local.vx << ',' << result->local.vy << ',' << result->local.vz;
    values(controls,result->local.acceleration);values(controls,result->local.thrust);values(controls,result->attitude.q_d);
    values(controls,result->body_rate_frd_radps);controls << ',' << result->collective_thrust_n << ',' << result->attitude.thrust_body[2] << '\n';
    const TerminalNominalControl requested{result->collective_thrust_n,result->body_rate_frd_radps};
#ifdef CONTACT_COMMON_SLEW_RECOVERY
    if (proposed && recovering) {
      const auto governed = slew_recovery_control(cache,requested,dt,owner.recovery_confirmed());
      events << "{\"kind\":\"RECOVERY_CONTROL\",\"time\":" << time << ",\"hold_s\":" << dt
        << ",\"feedback_confirmed\":" << owner.recovery_confirmed() << ",\"native_requested\":";
      emit(events,TerminalNominalModel::pack_control(requested));events << ",\"previous\":";
      emit(events,TerminalNominalModel::pack_control(cache));events << ",\"governed\":";
      if(governed){emit(events,TerminalNominalModel::pack_control(*governed));}else{events << "null";}
      events << "}\n";
      if(!governed){stopped=true;stop="RECOVERY_GOVERNOR_REJECTED";return;}
      adopt(*governed,"RECOVERY_GOVERNOR");if(stopped){return;}++recovery_count;return;
    }
#endif
    adopt(requested,"NATIVE_POSITION");
    if(stopped){return;}
    reference = Eigen::Quaterniond(result->attitude.q_d[0],result->attitude.q_d[1],result->attitude.q_d[2],result->attitude.q_d[3]);
    ASSERT_LE(std::abs(reference.squaredNorm()-1.),1e-5);reference.normalize();++native_count;
  };
  const auto refresh = [&](double now, bool position, bool ready) {
    auto clock = at(now);ASSERT_TRUE(owner.observe_vehicle_state({ownership_test::signal(clock)},clock));
    clock = at(now);ASSERT_TRUE(owner.observe_heartbeat(ownership_test::signal(clock),clock));
    clock = at(now);ASSERT_TRUE(owner.observe_recovery_source(ownership_test::signal(clock),clock));
    clock = at(now);ASSERT_TRUE(owner.observe_feedback(ownership_test::feedback(position,clock),clock));
    if (ready) {clock = at(now);ASSERT_TRUE(owner.set_terminal_ready(ownership_test::readiness(clock),clock));}
  };
  for (int cycle = 0; cycle < 600 && !stopped; ++cycle) {
    const double now = 1000.+.05*cycle, end = 1000.+.05*(cycle+1);ASSERT_NEAR(time,now,1e-10);
    const auto start = std::chrono::steady_clock::now();period_start=start;period_time_s=now; const auto & data = common.at(cycle);
    auto in = feedback(data,x,cache,cycle); const auto position = approach.update(in);
    ASSERT_TRUE(position.setpoint) << name << '/' << cycle;
    if (observed_source) {
      events << "{\"kind\":\"OBSERVED_INPUT\",\"time\":" << now << ",\"cycle\":" << cycle
        << ",\"epoch\":" << data.forecast.packet.epoch << ",\"sequence\":" << data.forecast.packet.sequence
        << ",\"valid\":" << data.forecast.packet.prediction_valid << ",\"H\":" << data.forecast.packet.channels[0].trusted_horizon_s
        << ",\"points\":" << data.forecast.packet.points.size() << ",\"nodes\":" << data.forecast.request.trajectory.nodes.size()
        << ",\"visual_fresh\":" << in.horizontal.tracking.visual_fresh << ",\"quality_age\":";
      if(std::isfinite(in.horizontal.tracking.estimate_age_s)){events << in.horizontal.tracking.estimate_age_s;}else{events << "null";}
      events << ",\"observation_time\":" << data.forecast.packet.observation_time_s << ",\"estimate\":";
      if(in.horizontal.tracking.estimated_state){
        const auto & e=*in.horizontal.tracking.estimated_state;events << "{\"p\":";emit(events,e.position_ned);
        events << ",\"v\":";emit(events,e.velocity_ned);events << ",\"time\":" << e.sample_time_s << ",\"cv_age\":" << in.estimator_state_age_s << '}';
      }else{events << "null";}
      events << ",\"source_endpoints\":";emit(events,data.terminal_times_s);events << ",\"body_p\":";
      emit(events,in.body.position_ned_m);events << ",\"body_v\":";emit(events,in.body.velocity_ned_mps);
      events << ",\"position_sp\":";emit(events,std::array<float,3>{position.setpoint->position[0],position.setpoint->position[1],position.setpoint->position[2]});events << ",\"velocity_sp\":[";
      for(int j=0;j<3;++j){if(j){events << ',';}if(std::isfinite(position.setpoint->velocity[j])){events << position.setpoint->velocity[j];}else{events << "null";}}
      events << "]}\n";
    }
    ContactCommonPeriodRecord period;
    const auto record_control_period = [&](bool held, bool terminal) {
      return period.emit(events,start,now,int(position.before),int(position.after),held,terminal);
    };
    const auto close_control_period = [&]() {
      const double elapsed=record_control_period(false,active && !recovering);
      if(elapsed>.05 && (!kRecordCommonTerminationPeriods || !stopped)){stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;}
      return !stopped;
    };
    if (proposed && position.after == FrozenVerticalState::TestHeight) {entered = true;}
    refresh(now,!body_feedback,entered && !recovering);
    std::optional<ContactWindowEvaluation> receipt_failure;
    if (pending_dispatch) {
      ASSERT_TRUE(pending_dispatch->dispatch);ASSERT_TRUE(pending_dispatch->pending_evidence);
      ContactWindowReceipt receipt;receipt.dispatch=*pending_dispatch->dispatch;
      receipt.previous={cache,cache_time,c.epoch,adopted};receipt.consumer_sequence=adopted+1;
      receipt.current=pending_dispatch->pending_evidence->initial;
      // 原source身份只保留创建记录；测量中心来自本执行器Ta实际x，绝不用nominal endpoint。
      receipt.current.execution.state=x;receipt.current.execution.uav={.0001,.0001,.0001,.0001};
      receipt.current.execution.control=receipt.current.execution.previous_control=cache;
      receipt.reference=ownership_test::reference(now,c.epoch);
      receipt.reference.quaternion_wxyz={reference.w(),reference.x(),reference.y(),reference.z()};
      const auto unchanged=TerminalNominalModel::pack_state(x);
      const auto received=task.accept_dispatch(receipt,owner,at(now));
      ASSERT_EQ(unchanged,TerminalNominalModel::pack_state(x));
      events << "{\"kind\":\"RECEIPT\",\"time\":" << now << ",\"creation_time\":" << receipt.dispatch.creation_time_s
        << ",\"creation_cycle\":" << pending_cycle << ",\"hold_end\":" << receipt.dispatch.hold_end_s
        << ",\"source_sequence\":" << receipt.current.source_sequence << ",\"generation\":" << task.generation()
        << ",\"state\":" << int(received.state) << ",\"owner\":" << int(owner.state()) << ",\"elapsed\":" << received.elapsed_s
        << ",\"x\":";emit(events,unchanged);events << ",\"cache\":";emit(events,TerminalNominalModel::pack_control(cache));
      events << ",\"reference\":";emit(events,receipt.reference.quaternion_wxyz);
      events << ",\"new_command\":";if(received.command){emit(events,TerminalNominalModel::pack_control(*received.command));}else{events << "null";}
      events << ",\"reason\":" << std::quoted(received.reason) << ",\"direct_plant_advances\":0}\n";
      if (received.command) {
        ASSERT_TRUE(received.evidence);terminal_nmpc_replay::Snapshot snapshot;snapshot.request=received.evidence->request;
        captured.push_back({name+"_tick_"+std::to_string(pending_cycle)+"_accepted",std::move(snapshot),received.evidence->solve});
        adopt(*received.command,"TERMINAL");if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}active=true;++terminal_count;
      } else {receipt_failure=received;}
      pending_dispatch.reset();
    }
    bool held = false, approach_sampled = false;
    if (proposed && entered && !recovering) {
      // 确认tick仍属POSITION；实际采用后才冻结锚点，禁止给两周期旧缓存重标时间。
      if (kFreshHandoverAnchor && pending_confirmation && owner.state() == RuntimeControlOwnershipState::TERMINAL_READY) {
        native_command(in.body,*position.setpoint,.05,false);if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}approach_sampled=true;
        events << "{\"kind\":\"ACTUAL_FRESH_POSITION_ANCHOR\",\"time\":" << now << ",\"cache_time\":" << cache_time
          << ",\"adoption\":" << adopted << "}\n";
      }
      if (owner.state() == RuntimeControlOwnershipState::TERMINAL_READY) {
        auto ref = ownership_test::reference(ref_origin,c.epoch);ref.quaternion_wxyz={reference.w(),reference.x(),reference.y(),reference.z()};
        auto command = ownership_test::command(cache_time,0,c.epoch);command.source_time_s = cache_time;
        command.normalized_thrust = cache.collective_thrust_n/kScale;
        for (int j = 0; j < 3; ++j) {command.body_rate_frd_rad_s[j] = cache.body_rate_sp_frd_radps[j];}
        ASSERT_TRUE(owner.freeze_previous_command(command,ref,at(now))) << owner.last_rejection_reason();
      }
      auto request = data; auto & f = request.forecast;
      f.request.x0 = x;f.request.previous_control = cache;f.initial.expected_generation = task.generation();
      f.initial.execution.state = x;f.initial.execution.previous_control = f.initial.execution.control = cache;
      f.initial.execution.previous_thrust_error_n = .001;f.initial.execution.previous_rate_error_radps = .0001;
      f.extrapolate_reservation_increments = true;
#ifdef CONTACT_COMMON_FIXED_STEP_REFINEMENT
      f.use_fixed_step_validated_refinement = true;
#endif
#ifdef CONTACT_COMMON_FIXED_STEP_NOMINAL
      f.use_fixed_step_nominal = true;
#endif
      if (method == 4) {
        for (auto & a : f.packet.points) {a.error={0.,0.,0.,0.};}
        f.initial.execution.uav={0.,0.,0.,0.};f.thrust_error_n=0.;f.rate_error_radps=0.;
        f.initial.execution.previous_thrust_error_n=0.;f.initial.execution.previous_rate_error_radps=0.;
      }
      if (method == 5) {f.request.variant=TerminalNmpcVariant::kCenterRelative;}
#ifdef CONTACT_COMMON_COLD_GAP_RESERVATION
      f.use_cold_gap_reservation = method == 5 || method == 6;
#endif
      if (method == 6) {f.request.variant=TerminalNmpcVariant::kZeroOrderHoldPrediction;}
      if (method == 7) {f.request.variant=TerminalNmpcVariant::kNoTerminalAttitude;}
      request.terminal_times_s.clear();
      for (double node : f.request.trajectory.node_times_s) {
        if (kCommonTerminal>now && std::abs(f.request.trajectory.epoch_origin_s+node-kCommonTerminal)<=1e-10) {request.terminal_times_s={kCommonTerminal};break;}
      }
#ifdef CONTACT_COMMON_GENERATE_OPPORTUNITIES
      if (continued && recommit_mode == 2 && recovery_acks != 0) {
        // 显式短可信时域故障；原20端点与完整mean不删，每个排除理由独立留存。
        for (auto & channel : f.packet.channels) {channel.trusted_horizon_s = .025;}
        events << "{\"kind\":\"NO_OPPORTUNITY_FAULT\",\"time\":" << now << ",\"trusted_horizon\":0.025,\"endpoints\":[";
        for (std::size_t j = 1; j < f.request.trajectory.node_times_s.size(); ++j) {
          if (j != 1) {events << ',';}
          events << "{\"time\":" << f.request.trajectory.epoch_origin_s+f.request.trajectory.node_times_s[j]
            << ",\"reason\":\"outside explicit .025s trusted horizon\"}";
        }
        events << "]}\n";
      }
      const auto generated=generate_contact_opportunities(request,now,purpose,expected_proof);
      if (!observed_source) {ASSERT_EQ(generated.status,ContactPredictionStatus::kAccepted)<<generated.reason;}
      request.terminal_times_s=generated.times_s;
      if (observed_source) {
        events << "{\"kind\":\"OBSERVED_OPPORTUNITIES\",\"time\":" << now << ",\"status\":" << int(generated.status)
          << ",\"reason\":" << std::quoted(generated.reason) << ",\"all_source_endpoints\":";
        emit(events,data.terminal_times_s);events << ",\"eligible\":";emit(events,generated.times_s);events << "}\n";
      }
#endif
#ifdef CONTACT_COMMON_LONGEST_HORIZON_FIRST
      request.prefer_longest_horizon=true;
#endif
      if (kBoundedCommonSearch || (continued && recovery_acks != 0)) {
        request.maximum_opportunity_attempts=2;request.opportunity_search_offset=search_offset;
      }
      if (continued && recovery_acks != 0 && kDelayedReentry) {
        request.delayed_adopted_control=ContactAdoptedControl{cache,cache_time,c.epoch,adopted};
        f.use_delayed_validated_history=true;
      }
      request.reference=ownership_test::reference(now,c.epoch);request.reference.quaternion_wxyz={reference.w(),reference.x(),reference.y(),reference.z()};
      if (request.delayed_adopted_control) {
        terminal_nmpc_replay::Snapshot outer;outer.request=f.request;
        outer_requests.emplace_back(name+"_tick_"+std::to_string(cycle)+"_outer_request.json",std::move(outer));
      }
      const auto before = TerminalNominalModel::pack_state(x);
      auto result = receipt_failure?*receipt_failure:task.evaluate(request,owner,at(now));
      EXPECT_EQ(before,TerminalNominalModel::pack_state(x));++plan_count;
      pending_confirmation = result.state == ContactWindowState::WAIT &&
        std::any_of(result.attempts.begin(),result.attempts.end(),[](const auto & a) {return a.evaluation.status==ContactTerminalStatus::kBound;});
      events << "{\"kind\":\"PLAN\",\"time\":" << now << ",\"cycle\":" << cycle << ",\"state\":" << int(result.state)
        << ",\"owner\":" << int(owner.state()) << ",\"reason\":" << std::quoted(result.reason) << ",\"elapsed\":" << result.elapsed_s
        << ",\"ref_origin\":" << ref_origin << ",\"reference\":";emit(events,request.reference.quaternion_wxyz);
      events << ",\"new_command\":";if (result.command) {emit(events,TerminalNominalModel::pack_control(*result.command));} else {events << "null";}
      events << ",\"direct_plant_advances\":0,\"attempts\":" << result.attempts.size();
#ifdef CONTACT_COMMON_GENERATE_OPPORTUNITIES
      events << ",\"offered_times\":";emit(events,request.terminal_times_s);events << ",\"selected_time\":";
      if(result.terminal_time_s){events << *result.terminal_time_s;}else{events << "null";}
      events << ",\"prefer_longest_horizon\":" << request.prefer_longest_horizon;
#endif
      if (continued) {
        events << ",\"generation\":" << task.generation() << ",\"recovery_acks\":" << recovery_acks
          << ",\"delayed_reentry\":" << (kDelayedReentry && recovery_acks!=0)
          << ",\"dispatch\":" << bool(result.dispatch) << ",\"retained_until\":";
        if(result.retained_control_until_s){events << *result.retained_control_until_s;}else{events << "null";}
      }
      events << "}\n";
      if (observed_source) {
        events << "{\"kind\":\"OBSERVED_ENDPOINT_RESULTS\",\"time\":" << now << ",\"endpoints\":[";
        for(std::size_t j=0;j<data.terminal_times_s.size();++j){
          if(j){events << ',';}const double endpoint=data.terminal_times_s[j];
          const auto a=std::find_if(result.attempts.begin(),result.attempts.end(),[endpoint](const auto & attempt){return attempt.terminal_time_s==endpoint;});
          const bool eligible=std::find(request.terminal_times_s.begin(),request.terminal_times_s.end(),endpoint)!=request.terminal_times_s.end();
          events << "{\"time\":" << endpoint << ",\"eligible\":" << eligible << ",\"status\":";
          if(a!=result.attempts.end()){events << int(a->evaluation.status) << ",\"reason\":" << std::quoted(a->evaluation.reason) << ",\"solver\":" << bool(a->diagnostics);}
          else{events << "null,\"reason\":" << std::quoted(!eligible?"SOURCE_OR_INITIAL_CONTRACT_REJECTED":"UNTRIED") << ",\"solver\":false";}
          events << '}';
        }
        events << "]}\n";
      }
      if (continued || kBoundedCommonSearch) {
        events << "{\"kind\":\"SEARCH_ACCOUNTING\",\"time\":" << now << ",\"budget\":" << request.maximum_opportunity_attempts
          << ",\"offset\":" << request.opportunity_search_offset << ",\"endpoints\":[";
        const auto & nodes=f.request.trajectory.node_times_s;
        for (std::size_t j=1;j<nodes.size();++j) {
          if (j!=1) {events << ',';}
          const double t=f.request.trajectory.epoch_origin_s+nodes[j];
          const bool covered=std::find(request.terminal_times_s.begin(),request.terminal_times_s.end(),t)!=request.terminal_times_s.end();
          const auto attempt=std::find_if(result.attempts.begin(),result.attempts.end(),[t](const auto & a){return a.terminal_time_s==t;});
          events << "{\"time\":" << t << ",\"classification\":" << std::quoted(!covered?"NO_TRUSTED_HORIZON":attempt==result.attempts.end()?"UNTRIED":"TRIED");
          if (kBoundedCommonSearch) {
            events << ",\"status\":";
            if (attempt==result.attempts.end()) {events << "null,\"reason\":\"UNTRIED\",\"solver\":false";}
            else {events << int(attempt->evaluation.status) << ",\"reason\":" << std::quoted(attempt->evaluation.reason)
              << ",\"solver\":" << bool(attempt->diagnostics);}
          }
          events << '}';
        }
        events << "],\"attempted_times\":[";
        for (std::size_t j=0;j<result.attempts.size();++j) {if(j){events << ',';}events << result.attempts[j].terminal_time_s;}
        events << "],\"expired_previous\":[";bool first=true;
        for (double t:previous_offered) {if(t<=now){if(!first){events << ',';}events << t;first=false;}}
        events << "]}\n";previous_offered=request.terminal_times_s;
        if (request.maximum_opportunity_attempts != 0 && !result.attempts.empty()) {
          const double last=result.attempts.back().terminal_time_s;
          const auto node=std::find_if(nodes.begin()+1,nodes.end(),[&](double t){return f.request.trajectory.epoch_origin_s+t==last;});
          ASSERT_NE(node,nodes.end());search_offset=(nodes.size()-1-std::distance(nodes.begin(),node)+1)%20;
        }
      }
      if (continued && result.state == ContactWindowState::COMMIT) {
        ASSERT_TRUE(result.terminal_time_s);
        if (!current_terminal) {
          current_terminal = result.terminal_time_s; committed_times.push_back(*current_terminal);
          events << "{\"kind\":\"COMMIT_LOCK\",\"time\":" << now << ",\"Tc\":" << *current_terminal
            << ",\"generation\":" << task.generation() << ",\"recovery_acks\":" << recovery_acks << "}\n";
        }
        ASSERT_DOUBLE_EQ(*current_terminal,*result.terminal_time_s);
      }
      for (std::size_t j = 0; j < result.attempts.size(); ++j) {
        auto & a=result.attempts[j];if(!a.diagnostics){continue;}
        if(request.delayed_adopted_control){ASSERT_TRUE(a.prepared_request);}
        terminal_nmpc_replay::Snapshot snapshot; snapshot.request=a.prepared_request?*a.prepared_request:f.request;
        snapshot.request.request_sequence=a.request_sequence;snapshot.request.fixed_terminal_time_s=a.terminal_time_s;
        const auto stem=name+"_tick_"+std::to_string(cycle)+"_attempt_"+std::to_string(j);
        if (kDeferTraceExport) {
          // 返回的诊断已独占且后续控制不再读取；转移所有权避免采用前再次复制全矩阵。
          captured.push_back({stem,std::move(snapshot),std::move(*a.diagnostics),a.evaluation.status==ContactTerminalStatus::kBound});
          a.diagnostics.reset();
        }
        else {
          terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
          terminal_nmpc_replay::write_result_json(stem+"_result.json",*a.diagnostics);
        }
      }
      // 原witness才包含实际通过的candidate；sanitized diagnostics永不晋升成控制候选。
      if (kDeferTraceExport && result.command) {
        ASSERT_TRUE(result.evidence);
        terminal_nmpc_replay::Snapshot snapshot; snapshot.request=result.evidence->request;
        captured.push_back({name+"_tick_"+std::to_string(cycle)+"_accepted",std::move(snapshot),result.evidence->solve,true});
      }
      if (result.command) {adopt(*result.command,"TERMINAL");if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}active=true;++terminal_count;}
      else if (result.dispatch) {
        ASSERT_TRUE(result.pending_evidence);ASSERT_TRUE(result.retained_prefix);ASSERT_TRUE(result.retained_control_until_s);
        pending_dispatch=result;pending_cycle=cycle;held=true;
        terminal_nmpc_replay::Snapshot snapshot;snapshot.request=result.pending_evidence->request;
        captured.push_back({name+"_tick_"+std::to_string(cycle)+"_pending",std::move(snapshot),result.pending_evidence->solve});
        events << "{\"kind\":\"DISPATCH\",\"time\":" << now << ",\"Ta\":" << result.dispatch->adoption_time_s
          << ",\"T\":" << *result.terminal_time_s << ",\"source_sequence\":" << result.pending_evidence->initial.source_sequence
          << ",\"generation\":" << result.dispatch->binder_generation << ",\"adoption\":" << adopted << ",\"cache_time\":" << cache_time
          << ",\"predicted\":";emit(events,TerminalNominalModel::pack_state(result.pending_evidence->initial.execution.state));
        const auto & b=result.pending_evidence->initial.execution.uav;
        events << ",\"future_ball\":";emit(events,std::array<double,4>{b.position_m,b.velocity_mps,b.orientation_rad,b.angular_velocity_radps});
        events << ",\"prefix_path\":";emit(events,result.retained_prefix->coverage.path_lower);
        events << ",\"prefix_terminal\":";emit(events,result.retained_prefix->coverage.terminal_lower);events << ",\"cells\":[";
        for(std::size_t j=0;j<result.retained_prefix->plan->cells.size();++j){
          if(j){events << ',';}const auto & cell=result.retained_prefix->plan->cells[j];
          events << "{\"a\":" << cell.left.execution_anchor_time_s << ",\"b\":" << cell.right.execution_anchor_time_s << ",\"x\":";
          emit(events,TerminalNominalModel::pack_state(cell.right.execution.state));const auto & e=cell.right.execution.uav;
          events << ",\"ball\":";emit(events,std::array<double,4>{e.position_m,e.velocity_mps,e.orientation_rad,e.angular_velocity_radps});events << '}';
        }
        events << "]}\n";
      }
      else if (result.retained_control_until_s) {
        ASSERT_TRUE(result.retained_prefix);ASSERT_TRUE(result.retained_prefix->coverage.terminal_feasible);held=true;
        events << "{\"kind\":\"QUALIFIED_TAIL\",\"time\":" << now << ",\"T\":" << *result.retained_control_until_s
          << ",\"path\":";emit(events,result.retained_prefix->coverage.path_lower);
        events << ",\"terminal\":";emit(events,result.retained_prefix->coverage.terminal_lower);events << "}\n";
      }
      else if (result.state == ContactWindowState::RECOVER || result.state == ContactWindowState::ABORT) {
        ASSERT_FALSE(result.evidence); recovering=true; recovery_start=now;recovery_z=x.position_com_ned_m.z();
        if (continued) {
          ++recovery_episodes;
          if (current_terminal && std::abs(now-*current_terminal)<=1e-10) {capture_end_times.push_back(now);}
          events << "{\"kind\":\"RECOVERY_BEGIN\",\"time\":" << now << ",\"generation\":" << task.generation()
            << ",\"episode\":" << recovery_episodes << ",\"z\":" << recovery_z << "}\n";
          current_terminal.reset();
        }
        events << "{\"kind\":\"RECOVERY_REQUEST\",\"time\":" << now+.002 << ",\"cache_time\":" << cache_time << "}\n";
        advance(now+.002,"AUTHORIZED_20MS_RECOVERY_GAP");if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}
        ASSERT_TRUE(owner.begin_recovery(at(now+.002))) << owner.last_rejection_reason();
        advance(now+.010,"AUTHORIZED_20MS_RECOVERY_GAP");if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}
        if (!(continued && recommit_mode == 3)) {refresh(now+.010,true,false);}
        body_feedback=false;
        events << "{\"kind\":\"POSITION_FEEDBACK\",\"time\":" << now+.010 << ",\"confirmed\":" << owner.recovery_confirmed() << "}\n";
        advance(now+.020,"AUTHORIZED_20MS_RECOVERY_GAP");if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}
        if (continued && recommit_mode == 3) {
          ASSERT_FALSE(owner.recovery_confirmed());
          ASSERT_FALSE(task.acknowledge_recovery(owner,at(now+.020)));
          const auto before_timeout = TerminalNominalModel::pack_state(x);
          const auto timeout = task.evaluate(request,owner,at(now+.801));
          ASSERT_EQ(timeout.state,ContactWindowState::ABORT);ASSERT_FALSE(timeout.command);
          ASSERT_EQ(before_timeout,TerminalNominalModel::pack_state(x));
          events << "{\"kind\":\"SOFTWARE_TIMEOUT\",\"time\":" << now+.801 << ",\"physical_time\":" << time
            << ",\"direct_plant_advances\":0,\"reason\":\"missing new POSITION feedback\"}\n";
          if(!close_control_period()){break;}
          stop="MISSING_FEEDBACK_ABORT";stopped=true;break;
        }
        ASSERT_TRUE(owner.recovery_confirmed());
        const auto current_feedback=feedback(data,x,cache,cycle);const auto measured=current_feedback.body;
        auto sp=*position.setpoint;
        if (observed_source) {
          if(current_feedback.horizontal.tracking.estimated_state && current_feedback.deck_vertical_velocity_ned_mps){
            const auto & mean=*current_feedback.horizontal.tracking.estimated_state;
            const double vz=*current_feedback.deck_vertical_velocity_ned_mps;
            auto d=recovery.update({mean.position_ned.z()-measured.position_ned_m.z(),false,true,true,.03});ASSERT_TRUE(d);
            sp.position[2]=static_cast<float>(mean.position_ned.z()+.1*vz-d->height_reference_m);
            sp.velocity[2]=static_cast<float>(std::clamp(vz+d->vertical_reference_velocity_ned_mps,-.6,.6));
          }else{events << "{\"kind\":\"INVALID_RECOVERY_FEEDBACK_HOLD\",\"time\":" << now << ",\"relative_update\":false}\n";}
        } else {
          const auto & mean=data.forecast.packet.points.at(4).mean;
          auto d=recovery.update({mean.position_ned_m.z()-measured.position_ned_m.z(),false,true,true,.03});ASSERT_TRUE(d);
          sp.position[2]=static_cast<float>(mean.position_ned_m.z()+.1*mean.velocity_ned_mps.z()-d->height_reference_m);
          sp.velocity[2]=static_cast<float>(std::clamp(mean.velocity_ned_mps.z()+d->vertical_reference_velocity_ned_mps,-.6,.6));
        }
        native_command(measured,sp,.03,true);
        if (kDeferTraceExport && !close_control_period()) {break;}
        advance(end,"INDEPENDENT_POSITION_RECOVERY");continue;
      } else if (owner.state()==RuntimeControlOwnershipState::HANDOVER_REQUESTED) {
        ASSERT_TRUE(owner.record_request_result({owner.request_generation(),ControlModeRequestResult::ACCEPTED},at(now+.001)));
        body_feedback=true;held=true;
        events << "{\"kind\":\"BODY_REQUEST_ACCEPTED\",\"time\":" << now+.001 << ",\"feedback_yet\":false}\n";
      }
    }
    if (recovering) {
      if (recovery_z-x.position_com_ned_m.z()>=.05 && x.velocity_com_ned_mps.z()<0. &&
        !(continued && recommit_mode == 4)) {
        ASSERT_TRUE(task.acknowledge_recovery(owner,at(now)));
        if (!continued) {if((observed_source || kRecordCommonTerminationPeriods) && !close_control_period()){break;}stop="RECOVERED_NO_TOUCHDOWN";stopped=true;break;}
        ++recovery_acks;
        ASSERT_EQ(task.state(),ContactWindowState::WAIT);
        ASSERT_EQ(owner.state(),RuntimeControlOwnershipState::APPROACH_CONTROL);
        events << "{\"kind\":\"RECOVERY_ACK\",\"time\":" << now << ",\"episode\":" << recovery_episodes
          << ",\"generation\":" << task.generation() << ",\"state\":" << int(task.state()) << ",\"owner\":" << int(owner.state())
          << ",\"cache_time\":" << cache_time << ",\"adoption\":" << adopted << ",\"recovery_z\":" << recovery_z << ",\"x\":";
        emit(events,TerminalNominalModel::pack_state(x));events << ",\"cache\":";emit(events,TerminalNominalModel::pack_control(cache));
        events << ",\"reference\":";emit(events,std::array<double,4>{reference.w(),reference.x(),reference.y(),reference.z()});events << "}\n";
        if (recommit_mode == 5) {
          task.abort("explicit manual abort after actual recovery",owner,at(now));
          if(!close_control_period()){break;}
          stop="MANUAL_AFTER_ACK_ABORT";stopped=true;break;
        }
        if (recovery_acks == 2) {
          if(!close_control_period()){break;}
          stop=recommit_mode == 2?"NO_SECOND_OPPORTUNITY_RECOVERED":capture_end_times.size()==2?
            "TWO_CAPTURES_RECOVERED_NO_TOUCHDOWN":"SECOND_CAPTURE_FAILED_RECOVERED";
          stopped=true;break;
        }
        // 原ack已清旧资格；保留实际cache/native/reference，下一tick才进行全新POSITION握手。
        recovering=false;active=false;body_feedback=false;pending_confirmation=false;
        if (!close_control_period()) {break;}
        advance(end,"INDEPENDENT_POSITION_RECOVERY");continue;
      }
      if (now-recovery_start>=.8) {
        task.abort("original independent recovery deadline",owner,at(now));
        if((continued || observed_source || kRecordCommonTerminationPeriods) && !close_control_period()){break;}
        stop="RECOVERY_TIMEOUT_ABORT";stopped=true;break;
      }
      auto sp=*position.setpoint;
      if (!observed_source || (in.horizontal.tracking.estimated_state && in.deck_vertical_velocity_ned_mps)) {
        auto d=recovery.update({in.horizontal.tracking.estimated_state->position_ned.z()-in.body.position_ned_m.z(),false,true,true,.05});ASSERT_TRUE(d);
        sp.position[2]=static_cast<float>(in.horizontal.tracking.estimated_state->position_ned.z()+.1*in.deck_vertical_velocity_ned_mps.value()-d->height_reference_m);
        sp.velocity[2]=static_cast<float>(std::clamp(*in.deck_vertical_velocity_ned_mps+d->vertical_reference_velocity_ned_mps,-.6,.6));
      }else{events << "{\"kind\":\"INVALID_RECOVERY_FEEDBACK_HOLD\",\"time\":" << now << ",\"relative_update\":false}\n";}
      native_command(in.body,sp,.05,false);
    } else if (!active && !held && !approach_sampled) {native_command(in.body,*position.setpoint,.05,false);}
    const double elapsed=record_control_period(held,active);
    if(elapsed>.05 && (!kRecordCommonTerminationPeriods || !stopped)){stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;break;}
    advance(end,recovering?"INDEPENDENT_POSITION_RECOVERY":"NORMAL_ZOH");
  }
  const auto before_export = TerminalNominalModel::pack_state(x);
  const auto owner_before_export = owner.state(); const auto generation_before_export = task.generation();
  const auto export_started = std::chrono::steady_clock::now();
  static bool retained_first_trace = false;  // 只影响任务退出后的证据副本。
  const bool execution_failed = stop != "RECOVERED_NO_TOUCHDOWN" && stop != "BUDGET_EXPIRED";
  for (const auto & trace : captured) {
    terminal_nmpc_replay::write_snapshot_json(trace.stem+"_request.json",trace.snapshot);
    const bool retained_dense = !retained_first_trace ||
      trace.stem.find("method_6_scene_4_tick_272_") != std::string::npos ||
      trace.stem.find("method_7_scene_3_tick_276_") != std::string::npos;
    const bool compact = kCompactSuccessExport && trace.bound && !retained_dense && !execution_failed;
    retained_first_trace = true;
    terminal_nmpc_replay::write_result_json(trace.stem+"_result.json",
      compact ? compact_success_trace(trace) : trace.result);
    auto retention = fresh(trace.stem+"_retention.json"); retention << std::boolalpha;
    retention << "{\"outer_bound\":" << trace.bound << ",\"compact_success\":" << compact
      << ",\"execution_failed\":" << execution_failed
      << ",\"all_failed_attempt_matrices_retained\":true,\"actual_solver_unchanged\":true}\n";
  }
  for (const auto & outer : outer_requests) {terminal_nmpc_replay::write_snapshot_json(outer.first,outer.second);}
  const double export_elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-export_started).count();
  ASSERT_EQ(before_export,TerminalNominalModel::pack_state(x));
  ASSERT_EQ(owner_before_export,owner.state());ASSERT_EQ(generation_before_export,task.generation());
  TerminalContinuousEvaluation end;ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,cache,cache,c.model,c.deck,time-1000.,&end));
  auto f=fresh(name+"_summary.json");f << "{\"scene\":" << scene << ",\"method\":" << method << ",\"end_time\":" << time
    << ",\"stop\":" << std::quoted(stop) << ",\"samples\":" << samples << ",\"native_commands\":" << native_count
    << ",\"terminal_commands\":" << terminal_count << ",\"plans\":" << plan_count << ",\"initial\":";
  emit(f,TerminalNominalModel::pack_state(initial));f << ",\"actual\":";emit(f,TerminalNominalModel::pack_state(x));
  f << ",\"last_control\":";emit(f,TerminalNominalModel::pack_control(cache));f << ",\"metrics\":";emit_metrics(f,end);
  f << ",\"actual_touchdown\":false,\"landing_success\":null,\"real_H_s\":0";
  if(observed_source){f << ",\"prediction_purpose\":" << std::quoted(
      purpose == ContactPredictionPurpose::kOfflineObservedNominal ? "OFFLINE_OBSERVED_NOMINAL" : "OFFLINE_SIMULATION_JOINT")
    << ",\"statistical_prediction_set_used\":" << (purpose == ContactPredictionPurpose::kOfflineSimulationJoint ? "true" : "false")
    << ",\"source_epoch\":" << c.epoch
    << ",\"derived_proof_sha256\":" << std::quoted(expected_proof) << ",\"physical33\":";emit(f,TerminalNominalModel::pack_parameters(c.model));}
  if (kDeferTraceExport) {
    f << ",\"deferred_trace_export\":true,\"fresh_handover_anchor\":" << kFreshHandoverAnchor << ",\"captured_records\":" << captured.size()
      << ",\"post_task_export_s\":" << export_elapsed << ",\"export_plant_advances\":0";
  }
#ifdef CONTACT_COMMON_SLEW_RECOVERY
  f << ",\"slew_recovery_enabled\":true,\"recovery_commands\":" << recovery_count;
#endif
  if (continued) {
    f << ",\"recommit_mode\":" << recommit_mode << ",\"recovery_episodes\":" << recovery_episodes
      << ",\"recovery_acks\":" << recovery_acks << ",\"committed_times\":";emit(f,committed_times);
    f << ",\"capture_end_times\":";emit(f,capture_end_times);
    f << ",\"delayed_reentry\":" << kDelayedReentry;
  }
  f << "}\n";
  if (continued && recommit_mode == 1) {
    EXPECT_EQ(stop,"TWO_CAPTURES_RECOVERED_NO_TOUCHDOWN");EXPECT_EQ(recovery_acks,2);
    ASSERT_EQ(committed_times.size(),2U);ASSERT_EQ(capture_end_times.size(),2U);
    EXPECT_GT(committed_times[1],committed_times[0]);EXPECT_EQ(committed_times,capture_end_times);
  }
  if (continued && recommit_mode == 2) {EXPECT_EQ(stop,"NO_SECOND_OPPORTUNITY_RECOVERED");EXPECT_EQ(committed_times.size(),1U);}
  if (continued && recommit_mode == 3) {EXPECT_EQ(stop,"MISSING_FEEDBACK_ABORT");EXPECT_EQ(recovery_acks,0);}
  if (continued && recommit_mode == 4) {EXPECT_EQ(stop,"RECOVERY_TIMEOUT_ABORT");EXPECT_EQ(recovery_acks,0);}
  if (continued && recommit_mode == 5) {EXPECT_EQ(stop,"MANUAL_AFTER_ACK_ABORT");EXPECT_EQ(recovery_acks,1);}
}

TEST(CommonContactCapture, ImmutableDiagnosticHasNoControllerOrPlantSideEffects)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  terminal_nmpc_replay::Snapshot snapshot;
  snapshot.request=terminal_nmpc_replay::make_request(c,c.initial_state,c.initial_previous_control,0);
  snapshot.request.fixed_terminal_time_s=kCommonTerminal;
  TerminalSolveResult failed;failed.raw_backend_status=2;failed.failure_reason="capture-only unit input, not a solver invocation";
  const auto previous=TerminalNominalModel::pack_control(snapshot.request.previous_control);
  const auto state=TerminalNominalModel::pack_state(snapshot.request.x0);
  const std::vector<RecordedTerminalTrace> captured{{"capture_only",snapshot,failed}};
  snapshot.request.x0.position_com_ned_m.x()+=1.;snapshot.request.trajectory.nodes.front().position_ned_m.x()+=1.;
  failed.raw_backend_status=0;failed.failure_reason.clear();
  EXPECT_EQ(TerminalNominalModel::pack_state(captured.front().snapshot.request.x0),state);
  EXPECT_EQ(TerminalNominalModel::pack_control(captured.front().snapshot.request.previous_control),previous);
  EXPECT_EQ(captured.front().snapshot.request.trajectory.nodes.front().position_ned_m,c.deck.origin_ned_m);
  EXPECT_EQ(captured.front().result.raw_backend_status,2);EXPECT_FALSE(captured.front().result.candidate);
  EXPECT_FALSE(std::filesystem::exists("capture_only_request.json"));
  EXPECT_FALSE(std::filesystem::exists("capture_only_result.json"));
}


TEST(CommonContactCapture, SuccessExportKeepsOuterRejectionsAndFailedAttemptsComplete)
{
  RecordedTerminalTrace trace; trace.bound = true;
  trace.result.raw_backend_status = 0;
  trace.result.attempts.resize(2);
  for (int i = 0; i < 2; ++i) {
    auto & a = trace.result.attempts[i]; a.active_steps = 3; a.raw_status = i == 0 ? 4 : 0;
    a.cached_linearization.active_steps = 3; a.cached_linearization.hessian_with_lm[0] = {9.};
    TerminalQpCurvatureEvent event; event.active_steps = 3; event.valid = true;
    event.hessian_before = {{1.}}; event.hessian_after = {{2.}};
    event.dynamics_a = {{3.}}; event.dynamics_b = {{4.}};
    event.reduced_before = {5.}; event.reduced_after = {6.}; a.curvature_events.push_back(event);
  }
  const auto compact = compact_success_trace(trace);
  ASSERT_EQ(compact.attempts.size(), 2u);
  EXPECT_FALSE(compact.attempts[0].curvature_events[0].hessian_before.empty());
  EXPECT_TRUE(compact.attempts[1].curvature_events[0].hessian_before.empty());
  EXPECT_FALSE(trace.result.attempts[1].curvature_events[0].hessian_before.empty());
  terminal_nmpc_replay::write_result_json("export_original.json", trace.result);
  terminal_nmpc_replay::write_result_json("export_compact.json", compact);
  trace.bound = false;  // 即使raw0，也必须保留外门拒绝的全部矩阵。
  terminal_nmpc_replay::write_result_json("export_outer_rejected.json", compact_success_trace(trace));
  EXPECT_FALSE(compact_success_trace(trace).attempts[1].curvature_events[0].hessian_before.empty());
  ContactWindowEvaluation returned; returned.command = TerminalNominalControl{15.,Eigen::Vector3d::Zero()};
  ContactWindowAttempt attempt; attempt.diagnostics = trace.result; returned.attempts.push_back(std::move(attempt));
  std::vector<RecordedTerminalTrace> captured;
  captured.push_back({"moved",{},std::move(*returned.attempts[0].diagnostics),false});
  returned.attempts[0].diagnostics.reset();
  ASSERT_TRUE(returned.command); EXPECT_DOUBLE_EQ(returned.command->collective_thrust_n,15.);
  EXPECT_FALSE(returned.attempts[0].diagnostics);
  terminal_nmpc_replay::write_result_json("export_moved.json",captured.front().result);
}

TEST(CommonContactMission, SameSourceInitialExecutionModelForAllMethodsAndAblations)
{
  for(int scene=0;scene<6;++scene){
    const auto id=static_cast<TerminalOfflineScenarioId>(scene);const auto c=TerminalNmpcClosedLoop::reference_scenario(id);
    TerminalNominalState initial;initial.position_com_ned_m={.04,-.025,-5.};std::vector<ContactWindowInput> common;common.reserve(600);
    for(int k=0;k<600;++k){auto source=window_test::input(id,initial,{14.715,Eigen::Vector3d::Zero()},k,1);
      common_source_file(scene,k,source);common.push_back(std::move(source));}
    for(int method=0;method<8;++method){common_mission(scene,method,common);}
  }
}

TEST(CommonContactFrozenConfirmation, OriginalCombinedHeldPredictionCompleteCycle)
{
  TerminalNominalState initial; initial.position_com_ned_m = {.04, -.025, -5.};
  std::vector<ContactWindowInput> common; common.reserve(600);
  for (int k = 0; k < 600; ++k) {
    auto source = window_test::input(TerminalOfflineScenarioId::kCombined,
      initial, {14.715, Eigen::Vector3d::Zero()}, k, 1);
    common_source_file(4, k, source); common.push_back(std::move(source));
  }
  common_mission(4, 6, common);
}
#ifdef CONTACT_COMMON_CONTINUE_AFTER_RECOVERY
#include "../contact_recommit_offline/contact_recommit_test.inc"
#endif
}  // namespace
}  // namespace aruco_precision_landing_cpp
