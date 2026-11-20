// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "warmup_estimator.hpp"
#include "frozen_vertical_profiles.hpp"
#include "frozen_source_profiles.hpp"
#include "observed_approach_control.hpp"
#include "contact_continuation.hpp"
#include "aruco_precision_landing_cpp/contact_candidate_rollout.hpp"
#include "aruco_precision_landing_cpp/contact_window_task.hpp"
#include <chrono>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/**
 * @brief 原.5m已提交后的限距接近参考候选，不授路径或采用资格。
 * @param original 原下降器输出；previous为真实提交参考，height为本次完整Source高度m。
 * @param dt 原50ms，horizon为原1s；非法/偏离原tracking门时返回nullopt，无状态副作用。
 * @return 原slow_rate下最多一个原时域距离的候选；原reached里程碑保留。
 */
inline std::optional<RelativeDescentOutput> release_compatible_reference(
  const RelativeDescentOutput & original,double previous,double height,double dt,double horizon)
{
  const auto p=frozen_vertical_profiles::descent();
  const double lower=p.minimum_test_height_m-p.slow_rate_mps*horizon;
  if(!original.reached_test_height||!std::isfinite(previous)||!std::isfinite(height)||
    dt!=.05||horizon!=1.||previous>p.minimum_test_height_m||previous<lower||
    lower<=frozen_vertical_profiles::window().minimum_relative_height_m){return std::nullopt;}
  auto out=original;out.height_reference_m=previous;
  if(std::abs(height-previous)<=p.max_reference_tracking_error_m){
    out.height_reference_m=std::max(lower,previous-p.slow_rate_mps*dt);
    out.phase=out.height_reference_m<previous?RelativeDescentPhase::kDescending:RelativeDescentPhase::kTestHeightHold;
  }else{out.phase=RelativeDescentPhase::kPaused;}
  out.vertical_reference_velocity_ned_mps=(previous-out.height_reference_m)/dt;
  out.reference_changed=out.height_reference_m!=previous;
  return out;
}

/** @brief 当前原profile的接近试算；副本、证据及控制均不代表实际采用。 */
struct ProposedApproachTrial
{
  bool admitted{false},reference_initialized{false};std::string reason;
  double now{},reference_before{},source_height{};std::uint64_t revision{},source_epoch{},source_sequence{};
  bool release_compatible{false};
  LandingWindowInput instantaneous_input;LandingWindowResult instantaneous;
  RelativeDescentController descent;NativePositionRateAdapter native;
  std::optional<RelativeDescentOutput> vertical;
  std::optional<NativeExecutionOutput> native_output;
  trajectory_setpoint_s setpoint=PositionControl::empty_trajectory_setpoint;
  TerminalNominalControl previous,requested,projected,governed;
  std::optional<ContactUncertaintyInput> prepared;
  ContactCandidateRolloutRequest request;ContactCandidateRolloutResult rollout;
  ProposedApproachTrial(const RelativeDescentController & d,const NativePositionRateAdapter & n)
  :descent(d),native(n) {}
};

/**
 * @brief 仅当前observed proposed的独立原下降状态；Source/完整50ms路径许可后才供采用。
 * @details 不修改冻结baseline或freshness；不运行plant、不发布、不改变owner。
 * 拒绝试算不提交下降/native积分；实际采用事实由调用方传入并绑定控制、序号与时刻。
 */
class ProposedApproach
{
public:
  using Clock=std::chrono::steady_clock;
  /** @brief 构造原profile；release_compatible显式启用原里程碑后的限距候选，默认关闭；不产生采用。 */
  explicit ProposedApproach(bool release_compatible=false)
  :descent_(frozen_vertical_profiles::descent()),release_compatible_(release_compatible) {}
  /**
   * @brief 只读enter即时门和当前Source，试算原native、两级投影及完整11点/10cell路径。
   * @param in 原Warmup反馈，body为NED body-origin；source含当前实际COM/previous及原packet。
   * @param baseline_sp 只复用原水平primitive；native复制后试算，不修改调用方积分。
   * @param guard 当前epoch/bounded用途及真实receipt validator；不得用恒true验证器替代来源证明。
   * @param position_confirmed 当前独立POSITION反馈；deadline含全部试算和证明真实费用。
   * @return admitted仅为候选许可；失败保留原因/已有证据，不推进真实状态。
   * @note 原异常转为候选拒绝；无外部控制副作用，Source数学失败仍由原runner先封口。
   */
  ProposedApproachTrial trial(const FrozenVerticalInput & in,const ContactWindowInput & source,
    const trajectory_setpoint_s & baseline_sp,const NativePositionRateAdapter & native,
    ContactPredictionGuard & guard,bool position_confirmed,Clock::time_point deadline) const
  {
    ProposedApproachTrial out(descent_,native);out.now=in.now_s;out.revision=revision_;
    out.reference_initialized=initialized_;out.reference_before=reference_;
    out.release_compatible=release_compatible_;
    out.previous=source.forecast.request.previous_control;
    const auto need=[](bool ok,const std::string & why) {if(!ok) {throw std::runtime_error(why);}};
    try {
      need(Clock::now()<deadline,"PROPOSED_DEADLINE");
      need(in.horizontal.tracking.dt_s==.05&&std::isfinite(in.now_s)&&in.now_s>=0.,"PROPOSED_CLOCK");
      const auto & e=in.horizontal.tracking.estimated_state;
      const auto prediction=e?MotionPredictor(frozen_source_profiles::motion()).predict(*e,in.estimator_state_age_s):std::nullopt;
      const bool valid=e&&e->position_ned.allFinite()&&e->velocity_ned.allFinite()&&e->covariance.allFinite()&&std::isfinite(e->sample_time_s);
      auto & w=out.instantaneous_input;w.now_s=in.now_s;
      w.visual_fresh=in.horizontal.tracking.visual_fresh;w.visual_age_s=in.horizontal.tracking.estimate_age_s;
      w.estimate_valid=valid;w.prediction_valid=prediction.has_value();
      w.horizontal_error_m=valid?(e->position_ned.head<2>()-in.body.position_ned_m.head<2>()).norm():INFINITY;
      w.horizontal_relative_speed_mps=valid?(e->velocity_ned.head<2>()-in.body.velocity_ned_mps.head<2>()).norm():INFINITY;
      w.relative_height_m=valid?e->position_ned.z()-in.body.position_ned_m.z():NAN;
      const bool attitude=std::isfinite(in.attitude_age_s)&&in.attitude_age_s>=0.&&in.attitude_age_s<=frozen_vertical_profiles::window().max_visual_age_s;
      w.deck_roll_rad=attitude?in.deck_roll_rad:NAN;w.deck_pitch_rad=attitude?in.deck_pitch_rad:NAN;
      out.instantaneous=LandingWindow(frozen_vertical_profiles::window()).update(w);
      need(out.instantaneous.conditions_currently_satisfied,"PROPOSED_INSTANTANEOUS_GATE");
      const auto & f=source.forecast;const auto & p=f.packet;
      out.source_epoch=p.epoch;out.source_sequence=p.sequence;
      need(p.origin_time_s==in.now_s&&p.observation_time_s==in.now_s&&p.points.size()==201&&f.points.size()==201,
        "PROPOSED_CURRENT_SOURCE");
      need(!initialized_||(p.epoch==epoch_&&p.sequence>sequence_&&in.now_s>last_time_),"PROPOSED_SOURCE_NOT_ADVANCED");
      std::string reason;need(guard.ingest(p,in.now_s,&reason)==ContactPredictionStatus::kAccepted,"PROPOSED_SOURCE: "+reason);
      const auto & mean=p.points.front().mean;
      out.source_height=mean.position_ned_m.z()-in.body.position_ned_m.z();
      const auto limits=frozen_vertical_profiles::window();
      need(std::isfinite(out.source_height)&&out.source_height>=limits.minimum_relative_height_m&&out.source_height<=limits.maximum_relative_height_m,
        "PROPOSED_SOURCE_HEIGHT");
      out.vertical=out.descent.update({out.source_height,true,true,false,.05});need(bool(out.vertical),"PROPOSED_HEIGHT");
      if(release_compatible_&&initialized_&&reached_){
        for(const auto & channel:p.channels){need(channel.trusted_horizon_s==1.,"PROPOSED_RELEASE_SOURCE_HORIZON");}
        out.vertical=release_compatible_reference(*out.vertical,reference_,out.source_height,.05,p.points.back().mean.relative_time_s);
        need(bool(out.vertical),"PROPOSED_RELEASE_REFERENCE");
      }
      out.setpoint=baseline_sp;
      out.setpoint.position[2]=static_cast<float>(mean.position_ned_m.z()-out.vertical->height_reference_m);
      out.setpoint.velocity[2]=static_cast<float>(std::clamp(mean.velocity_ned_mps.z()+out.vertical->vertical_reference_velocity_ned_mps,
        -frozen_vertical_profiles::vertical_limit,frozen_vertical_profiles::vertical_limit));
      out.native_output=out.native.update(in.body,out.setpoint,.05);need(bool(out.native_output),"PROPOSED_NATIVE");
      out.requested={out.native_output->collective_thrust_n,out.native_output->body_rate_frd_radps};
      const auto projected=observed_approach_control(out.previous,out.requested);need(bool(projected),"PROPOSED_PROJECTION");out.projected=*projected;
      const auto governed=actual_contact::bounded_actual_position_control(out.previous,out.projected,.05,position_confirmed);
      need(bool(governed),"PROPOSED_GOVERNOR");out.governed=*governed;
      auto & r=out.request;r.initial=f.initial;
      need(TerminalNominalModel::pack_state(r.initial.execution.state)==TerminalNominalModel::pack_state(f.request.x0)&&
        TerminalNominalModel::pack_control(r.initial.execution.control)==TerminalNominalModel::pack_control(out.previous)&&
        TerminalNominalModel::pack_control(r.initial.execution.previous_control)==TerminalNominalModel::pack_control(out.previous),"PROPOSED_PREVIOUS_OR_STATE");
      r.initial.execution.control=out.governed;r.initial.execution.thrust_error_n=.001;
      r.initial.execution.previous_thrust_error_n=.001;r.initial.execution.previous_rate_error_radps=.0001;
      for(std::size_t j=0;j<=10;++j) {
        need(p.points[j].mean.relative_time_s==static_cast<double>(j)/200.&&f.points[j].point_index==j&&
          f.points[j].time_s==p.origin_time_s+p.points[j].mean.relative_time_s,"PROPOSED_DENSE_GRID");
        r.points.push_back(f.points[j]);
      }
      need(r.points.front().time_s==in.now_s&&r.points.back().time_s==in.now_s+.05,"PROPOSED_HOLD_CLOCK");
      r.holds.push_back({in.now_s+.05,out.governed,.001,.0001});r.terminal_interval_begin_s=in.now_s+.05;
      const auto prepared=guard.prepare(r.initial);need(bool(prepared.contact_input),"PROPOSED_PREPARE");out.prepared=prepared.contact_input;
      out.rollout=ContactCandidateRollout::build(guard,r);
      need(out.rollout.plan&&out.rollout.coverage.valid&&out.rollout.coverage.path_feasible&&out.rollout.coverage.cells.size()==10,
        "PROPOSED_COMPLETE_PATH: "+out.rollout.coverage.reason);
      need(Clock::now()<deadline,"PROPOSED_DEADLINE");out.admitted=true;out.reason="PROPOSED_COMPLETE_50MS_PATH";
    } catch(const std::exception & error) {out.reason=error.what();}
    return out;
  }
  /**
   * @brief 绑定实际ADOPT后原子提交副本；失败不改参考、native或lastSP。
   * @param actual_control 实际控制，须与已证明最终控制逐值相同；序号须恰增1。
   * @param actual_adopt_time 须等于计划锚点；strict晚到须由原实际snapshot明确拒绝。
   * @return 许可、版本、控制、序号和时刻全匹配才true；无异常/plant副作用。
   */
  bool commit(const ProposedApproachTrial & trial,NativePositionRateAdapter & native,
    const TerminalNominalControl & actual_control,std::uint64_t adoption_before,std::uint64_t adoption_after,double actual_adopt_time)
  {
    if(!trial.admitted||!trial.vertical||trial.revision!=revision_||trial.release_compatible!=release_compatible_||adoption_before==UINT64_MAX||adoption_after!=adoption_before+1||
      actual_adopt_time!=trial.now||TerminalNominalModel::pack_control(actual_control)!=TerminalNominalModel::pack_control(trial.governed)) {return false;}
    if(initialized_&&(trial.now<=last_time_||trial.source_epoch!=epoch_||trial.source_sequence<=sequence_)) {return false;}
    if(!trial.rollout.plan||!trial.rollout.coverage.valid||!trial.rollout.coverage.path_feasible||
      trial.request.holds.size()!=1||trial.rollout.plan->cells.size()!=10||trial.rollout.coverage.cells.size()!=10||
      TerminalNominalModel::pack_control(trial.request.holds.front().control)!=TerminalNominalModel::pack_control(trial.governed)||
      TerminalNominalModel::pack_control(trial.rollout.plan->cells.front().left.execution.control)!=TerminalNominalModel::pack_control(trial.governed)) {return false;}
    descent_=trial.descent;native=trial.native;initialized_=true;reference_=trial.vertical->height_reference_m;
    reached_=trial.vertical->reached_test_height;last_=trial.setpoint;epoch_=trial.source_epoch;sequence_=trial.source_sequence;last_time_=trial.now;
    ++revision_;return true;
  }
  /** @brief 原POSITION成功采用后记住其实际位置目标；不提交proposed参考，旧trial失效。 */
  void remember_position(const trajectory_setpoint_s & setpoint) {last_=setpoint;++revision_;}
  /** @brief last-adopted或原bootstrap位置持位并清全部FF；未资格，不改参考/内部状态。 */
  trajectory_setpoint_s hold(const trajectory_setpoint_s & bootstrap) const
  {
    const auto & saved=last_?*last_:bootstrap;auto out=PositionControl::empty_trajectory_setpoint;
    for(int j=0;j<3;++j) {out.position[j]=saved.position[j];}out.yaw=saved.yaw;return out;
  }
  bool initialized() const {return initialized_;}
  double reference() const {return reference_;}
  bool reached() const {return reached_&&reference_<=.5;}
private:
  RelativeDescentController descent_;std::optional<trajectory_setpoint_s> last_;
  bool release_compatible_{false};
  bool initialized_{false},reached_{false};double reference_{};std::uint64_t revision_{};
  std::uint64_t epoch_{},sequence_{};double last_time_{};
};
}
