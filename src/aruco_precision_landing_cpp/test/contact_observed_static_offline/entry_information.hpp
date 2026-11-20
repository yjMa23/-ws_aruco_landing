// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "sensor_source.hpp"
#include "aruco_precision_landing_cpp/contact_window_task.hpp"
#include "aruco_precision_landing_cpp/contact_observed_clock_grid.hpp"
#include "terminal_continuous_plant.hpp"
#include <algorithm>
#include <optional>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/** @brief 最近真实commit/reached的50ms锚；不由reference或信息分数构造。 */
struct EntryAnchor
{
  int tick{};double time{},hold_end_s{};std::uint64_t epoch{},adoption_sequence{};
  TerminalNominalControl control;
};
/**
 * @brief 原下一帧首命令创建时间门的真实标量输入，单位s；不授owner资格。
 * @note cache取最后ADOPT，next取原loop的end，上限与owner共用同一limits；可选原grid只筛首次确认，不改时钟。
 */
struct EntryCacheTiming
{
  double actual_cache_time_s{NAN},next_model_time_s{NAN},maximum_creation_gap_s{NAN};
  std::optional<ContactObservedClockGrid> observed_clock_grid;
};
/** @brief 同原实际时钟比较预算核紧邻tick/最后ADOPT/缓存；不修改记录时刻。 */
inline bool entry_anchor_matches(const EntryAnchor & a,int tick,double now,std::uint64_t epoch,
  std::uint64_t adoption,const TerminalNominalControl & cache)
{
  return a.tick+1==tick&&a.epoch==epoch&&a.adoption_sequence==adoption&&
    std::isfinite(a.time)&&std::isfinite(a.hold_end_s)&&std::isfinite(now)&&
    std::abs(a.hold_end_s-a.time-.05)<=1e-10&&std::abs(a.hold_end_s-now)<=1e-10&&
    TerminalNominalModel::pack_control(a.control)==TerminalNominalModel::pack_control(cache);
}
namespace entry_detail
{
template<class V> inline Json vector(const V & value)
{Json out=Json::array();for(Eigen::Index j=0;j<value.size();++j){out.push_back(value(j));}return out;}
inline Json number(double x){return std::isfinite(x)?Json(x):Json(nullptr);}
inline Json radii(const ContactRigidBodyErrorBounds & b)
{return {b.position_m,b.velocity_mps,b.orientation_rad,b.angular_velocity_radps};}
/** @brief 原braking seed的5mm捕获参考，仅作信息质量，不声称执行可达。 */
inline void reference(ContactUncertaintyInput & i)
{
  const auto rd=i.deck.orientation_deck_up_to_ned.toRotationMatrix();
  const Eigen::Quaterniond q=i.deck.orientation_deck_up_to_ned*Eigen::Quaterniond(0.,1.,0.,0.);
  const auto rb=q.toRotationMatrix();const Eigen::Vector3d offset=
    rd*(i.deck.desired_contact_position_deck_m+Eigen::Vector3d(0.,0.,.005))-
    rb*(i.parameters.r_bc_body_m-i.parameters.r_bg_body_m);
  i.state.orientation_body_frd_to_ned=q;i.state.position_com_ned_m=i.deck.position_ned_m+offset;
  i.state.velocity_com_ned_mps=i.deck.velocity_ned_mps+rd*i.deck.desired_contact_velocity_deck_mps+
    (rd*i.deck.angular_velocity_deck_radps).cross(offset);
  i.control.body_rate_sp_frd_radps=rb.transpose()*rd*i.deck.angular_velocity_deck_radps;
}
}

/**
 * @brief 原guard/held rollout/参考42及下一帧screen的信息policy，无solver或控制副作用。
 * @param source 当前共同packet/实际状态与previous；validator必须来自当次真实reader。
 * @param deadline 原绝对任务截止s，尾段仍要求T+1<=deadline。
 * @param cache_timing 实际缓存、原下一网格与owner同配置上限；不重标或更新缓存。
 * @return JSON质量报告；数学失败INFORMATION_DEFERRED，缓存时间失败TIME_CONTRACT_DEFERRED，均不授Bound。
 * @note 同一完整held路径前缀复用原逐cell递推；虚拟参考不是实际held末状态。
 */
inline Json entry_information(const ContactWindowInput & source,double deadline,
  ContactPredictionPurpose purpose,ContactOfflinePredictionValidator validator,const EntryCacheTiming & cache_timing,bool terminal_release=false)
{
  using namespace entry_detail;auto f=source.forecast;auto & initial=f.initial;
  const double creation_gap=cache_timing.next_model_time_s-cache_timing.actual_cache_time_s;
  // Use the original binary64 subtraction and cap, including its actual wire-grid ulp differences.
  const bool cache_ok=std::isfinite(cache_timing.actual_cache_time_s)&&cache_timing.actual_cache_time_s>0.&&
    std::isfinite(cache_timing.next_model_time_s)&&cache_timing.next_model_time_s>cache_timing.actual_cache_time_s&&
    std::isfinite(cache_timing.maximum_creation_gap_s)&&cache_timing.maximum_creation_gap_s>0.&&
    std::isfinite(creation_gap)&&creation_gap<=cache_timing.maximum_creation_gap_s;
  initial.execution.previous_thrust_error_n=.001;initial.execution.previous_rate_error_radps=.0001;
  const auto & trajectory=f.request.trajectory;
  const bool clock_pair_enforced=cache_timing.observed_clock_grid.has_value();
  bool clock_grid_valid=false;Json clock_grid=nullptr;
  if(clock_pair_enforced) {
    const auto & grid=*cache_timing.observed_clock_grid;
    clock_grid={{"base_time_s",number(grid.base_time_s)},{"source_tick",grid.source_tick},{"current_tick",grid.current_tick}};
    clock_grid_valid=grid.source_tick==grid.current_tick&&
      contact_observed_grid_start(grid,f.packet.origin_time_s,initial.now_s,0)&&
      f.packet.sequence==grid.source_tick+1&&f.request.initial_node_index==0&&initial.point_index==0&&
      f.request.request_time_s==initial.now_s&&trajectory.epoch_origin_s==f.packet.origin_time_s&&
      trajectory.source_time_s==f.packet.origin_time_s&&trajectory.evaluation_time_s==f.packet.origin_time_s&&
      cache_timing.next_model_time_s==grid.base_time_s+.05*(grid.current_tick+1)&&trajectory.node_times_s.size()==21;
    for(std::size_t n=0;n<trajectory.node_times_s.size();++n) {
      clock_grid_valid=clock_grid_valid&&trajectory.node_times_s[n]==static_cast<double>(n)/20.;
    }
  }
  Json out={{"schema","observed_entry_information_v1"},{"scope","INFORMATION_POLICY_ONLY_NOT_WITNESS"},
    {"now",number(initial.now_s)},{"source_identity",nullptr},{"source_valid",false},
    {"reason","INFORMATION_DEFERRED"},{"current_quality_values",nullptr},{"current39_nonnegative",false},
    {"held_next_state",nullptr},{"offers20",Json::array()},{"information_ready",false},
    {"observed_clock_grid",clock_grid},{"first_confirmation_clock_grid_valid",clock_grid_valid},
    {"cache_creation_pair",{{"actual_cache_time_s",number(cache_timing.actual_cache_time_s)},
      {"next_model_time_s",number(cache_timing.next_model_time_s)},
      {"maximum_creation_gap_s",number(cache_timing.maximum_creation_gap_s)},
      {"creation_gap_s",number(creation_gap)},{"valid",cache_ok}}},
    {"initial_execution",{{"current_thrust_error_n",initial.execution.thrust_error_n},
      {"previous_thrust_error_n",initial.execution.previous_thrust_error_n},
      {"previous_rate_error_radps",initial.execution.previous_rate_error_radps},
      {"uav",radii(initial.execution.uav)},{"uav_motion",{initial.execution.uav_motion.speed_mps,
        initial.execution.uav_motion.acceleration_mps2,initial.execution.uav_motion.angular_speed_radps,
        initial.execution.uav_motion.angular_acceleration_radps2}},
      {"held_thrust_error_n",f.thrust_error_n},{"held_rate_error_radps",f.rate_error_radps}}}};
  if(terminal_release){out["terminal_thrust_upper_n"]=nullptr;}
  for(std::size_t n=1;n<trajectory.node_times_s.size();++n){
    const double T=trajectory.epoch_origin_s+trajectory.node_times_s[n];
    const double T_next=cache_timing.next_model_time_s+trajectory.node_times_s[n-1];
    const double T_actual=clock_pair_enforced?cache_timing.observed_clock_grid->base_time_s+
      .05*(cache_timing.observed_clock_grid->source_tick+n):NAN;
    const bool clock_pair=clock_grid_valid&&n>1&&std::isfinite(T)&&std::isfinite(T_next)&&
      std::isfinite(T_actual)&&T==T_next&&T==T_actual;
    out["offers20"].push_back({{"N",n},{"T",T},{"h",trajectory.node_times_s[n]},
      {"T_next",number(T_next)},{"T_actual",number(T_actual)},{"first_confirmation_clock_pair",clock_pair},
      {"tail_budget",std::isfinite(T)&&T+1.<=deadline},{"reference_quality_values",nullptr},
      {"quality_pass",false},{"execution_radii",nullptr},{"source_radii",nullptr},
      {"reference_state",nullptr},{"reference_control",nullptr},{"nextscreen",nullptr},
      {"policy_eligible",false},{"policy_applied",true},{"reason","INFORMATION_DEFERRED"}});
  }
  try {
    if(trajectory.node_times_s.size()!=21||f.points.size()!=201||f.packet.points.size()!=201||
      !std::isfinite(deadline)){throw std::runtime_error("current complete forecast unavailable");}
    ContactPredictionGuard guard(initial.epoch,initial.clock,purpose,{},std::move(validator));
    // The new guard owns generation1; the caller's task generation is unrelated to this read-only query.
    initial.expected_generation=guard.generation();std::string reason;
    if(guard.ingest(f.packet,initial.now_s,&reason)!=ContactPredictionStatus::kAccepted){throw std::runtime_error(reason);}
    out["source_valid"]=true;
    if(terminal_release){out["terminal_thrust_upper_n"]=std::min(30.,f.request.parameters.mass_kg*f.request.parameters.gravity_mps2);}
    const auto current=guard.prepare(initial);
    if(!current.contact_input){throw std::runtime_error(current.reason);}
    const auto current_quality=ContactUncertaintyTightening::evaluate(*current.contact_input);
    if(!current_quality.valid){throw std::runtime_error(current_quality.failure_reason);}
    out["current_quality_values"]=vector(current_quality.path_lower);
    const bool current_ok=current_quality.path_lower.minCoeff()>=0.;out["current39_nonnegative"]=current_ok;
    TerminalNominalState next=initial.execution.state;
    for(int k=0;k<10;++k){TerminalNominalState value;if(!TerminalContinuousPlant::step(next,
        initial.execution.previous_control,f.request.parameters,.005,&value,&reason)){throw std::runtime_error(reason);}next=value;}
    out["held_next_state"]=vector(TerminalNominalModel::pack_state(next));
    auto next_current=initial.execution;next_current.state=next;
    next_current.control=next_current.previous_control=initial.execution.previous_control;
    ContactCandidateRolloutRequest held;held.initial=initial;held.points=f.points;
    held.terminal_interval_begin_s=f.points.back().time_s;
    held.holds.push_back({f.points.back().time_s,initial.execution.previous_control,f.thrust_error_n,f.rate_error_radps});
    const auto rollout=ContactCandidateRollout::build(guard,held);
    if(!rollout.plan||!rollout.coverage.valid){throw std::runtime_error(rollout.coverage.reason);}
    for(std::size_t n=1;n<=20;++n){auto & row=out["offers20"][n-1];
      const auto & point=rollout.plan->cells.at(n*10-1).right;
      const auto prepared=guard.prepare(point);if(!prepared.contact_input){throw std::runtime_error(prepared.reason);}
      auto reference=*prepared.contact_input;entry_detail::reference(reference);
      const auto quality=ContactUncertaintyTightening::evaluate(reference);
      if(!quality.valid){throw std::runtime_error(quality.failure_reason);}
      bool quality_ok=true;for(double value:quality.terminal_lower){quality_ok=quality_ok&&value>1e-9+2e-12*std::abs(value);}
      row["reference_quality_values"]=vector(quality.terminal_lower);row["quality_pass"]=quality_ok;
      row["execution_radii"]=radii(prepared.contact_input->uav);row["source_radii"]=radii(prepared.contact_input->deck_error);
      row["reference_state"]=vector(TerminalNominalModel::pack_state(reference.state));
      row["reference_control"]=vector(TerminalNominalModel::pack_control(reference.control));
      bool excluded=false;if(n>1){const auto & terminal=*prepared.contact_input;
        const auto broad=ContactTerminalCandidate::screen(next_current,terminal,(n-1)*TerminalNominalModel::kNominalDtS);
        const auto vertical=ContactTerminalCandidate::screen_vertical(next_current,terminal,static_cast<int>(n-1),
          terminal_release?std::min(30.,f.request.parameters.mass_kg*f.request.parameters.gravity_mps2):30.);
        excluded=(broad.valid&&!broad.not_excluded)||(vertical.valid&&vertical.applicable&&!vertical.not_excluded);
        row["nextscreen"]={{"remaining_steps",n-1},{"broad_valid",broad.valid},{"broad_not_excluded",broad.not_excluded},
          {"broad_separation_m",number(broad.separation_lower_m)},{"vertical_valid",vertical.valid},
          {"vertical_applicable",vertical.applicable},{"vertical_not_excluded",vertical.not_excluded},
          {"vertical_separation_m",number(vertical.separation_lower_m)},
          {"vertical_velocity_separation_mps",number(vertical.velocity_separation_lower_mps)},{"reason",vertical.reason}};}
      const bool eligible=cache_ok&&current_ok&&quality_ok&&n>1&&!excluded&&row.at("tail_budget").get<bool>()&&(!clock_pair_enforced||row.at("first_confirmation_clock_pair").get<bool>());
      row["policy_eligible"]=eligible;row["reason"]=eligible?"INFORMATION_READY_NOT_BOUND":
        cache_ok&&(!clock_pair_enforced||row.at("first_confirmation_clock_pair").get<bool>())?"INFORMATION_DEFERRED":"TIME_CONTRACT_DEFERRED";
      out["information_ready"]=out.at("information_ready").get<bool>()||eligible;
    }
    out["reason"]=out.at("information_ready").get<bool>()?"INFORMATION_READY_NOT_BOUND":
      cache_ok&&(!clock_pair_enforced||clock_grid_valid)?"INFORMATION_DEFERRED":"TIME_CONTRACT_DEFERRED";
  }catch(const std::exception & error){out["reason"]=std::string("INFORMATION_DEFERRED: ")+error.what();
    out["information_ready"]=false;for(auto & row:out["offers20"]){row["policy_eligible"]=false;row["reason"]="INFORMATION_DEFERRED";}}
  return out;
}

struct EntryPolicySearch
{
  std::vector<double> times;unsigned effective_offset{};Json report;
};
/** @brief 原20池循环顺序投影；真实pending/COMMIT仅绕quality，原尾预算始终保留。 */
inline EntryPolicySearch entry_policy_search(const std::vector<double> & all,const Json & information,
  bool real_pending_or_commit,bool longest,unsigned offset,double deadline)
{
  EntryPolicySearch out;std::vector<double> ordered=all;if(longest){std::reverse(ordered.begin(),ordered.end());}
  if(!ordered.empty()){std::rotate(ordered.begin(),ordered.begin()+offset%ordered.size(),ordered.end());}
  const auto eligible=[&](double T){if(T+1.>deadline){return false;}if(real_pending_or_commit){return true;}
    for(const auto & row:information.at("offers20")){if(row.at("T").get<double>()==T){return row.at("policy_eligible").get<bool>();}}return false;};
  std::vector<double> selected;for(double T:ordered){if(eligible(T)){selected.push_back(T);}}
  out.times=selected;std::sort(out.times.begin(),out.times.end());auto native=out.times;
  if(longest){std::reverse(native.begin(),native.end());}if(!selected.empty()){
    out.effective_offset=static_cast<unsigned>(std::find(native.begin(),native.end(),selected[0])-native.begin());}
  out.report={{"old_offset",offset},{"effective_offset",out.effective_offset},
    {"ordered_times",selected},{"eligible_times",out.times},{"policy_applied",!real_pending_or_commit}};
  return out;
}
}
