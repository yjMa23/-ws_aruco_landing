// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "proposed_approach.hpp"

namespace aruco_precision_landing_cpp::observed_static_offline
{
namespace proposed_detail
{
inline Json number(double value) {return std::isfinite(value)?Json(value):Json(nullptr);}
template<class V> Json vector(const V & values)
{Json out=Json::array();for(int j=0;j<values.size();++j) {out.push_back(number(values[j]));}return out;}
template<class V> Json three(const V & values)
{return {number(values[0]),number(values[1]),number(values[2])};}
inline Json packed(const ContactUncertaintyInput & c)
{
  Eigen::Matrix<double,90,1> r;
  r<<TerminalNominalModel::pack_state(c.state),TerminalNominalModel::pack_control(c.control),TerminalNominalModel::pack_control(c.previous_control),
    TerminalNominalModel::pack_deck_node(c.deck),TerminalNominalModel::pack_parameters(c.parameters),c.uav.position_m,c.uav.velocity_mps,c.uav.orientation_rad,
    c.uav.angular_velocity_radps,c.deck_error.position_m,c.deck_error.velocity_mps,c.deck_error.orientation_rad,c.deck_error.angular_velocity_radps,
    c.thrust_error_n,c.previous_thrust_error_n,c.previous_rate_error_radps,c.time_error_s,c.uav_motion.speed_mps,c.uav_motion.acceleration_mps2,
    c.uav_motion.angular_speed_radps,c.uav_motion.angular_acceleration_radps2,c.deck_motion.speed_mps,c.deck_motion.acceleration_mps2,
    c.deck_motion.angular_speed_radps,c.deck_motion.angular_acceleration_radps2;return vector(r);
}
inline Json coverage(const ProposedApproachTrial & t)
{
  const auto & r=t.rollout;Json payload=nullptr;
  if(r.plan) {Json cells=Json::array();for(std::size_t j=0;j<r.coverage.cells.size();++j) {
      const auto & c=r.coverage.cells[j];const auto & right=r.plan->cells.at(j).right.execution;Eigen::Matrix<double,61,1> row;
      row<<c.path_lower,c.curvature_mps2,c.enclosing_duration_s,c.mean_closure_errors,TerminalNominalModel::pack_state(right.state),
        right.uav.position_m,right.uav.velocity_mps,right.uav.orientation_rad,right.uav.angular_velocity_radps;cells.push_back(vector(row));}
    payload={vector(r.coverage.path_lower),vector(r.coverage.terminal_lower),cells};}
  return {{"valid",r.coverage.valid},{"path_feasible",r.coverage.path_feasible},{"terminal_feasible",r.coverage.terminal_feasible},
    {"reason",r.coverage.reason},{"payload",payload}};
}
}
/**
 * @brief 无损记录同一次试算及实际采用事实；不重算数学、不修改控制或文件。
 * @param receipt 本次真实凭证；H0允许null，不能由本函数生成来源资格。
 * @param committed 当前controller是否已提交此trial；adopted及控制/序号/时刻须来自实际actor。
 * @return 原JSON schema；未形成的native/参考/输入证据为null，非有限数显式null。
 * @note 调用方追加mode、真实wall时钟、native cold/prefix语义和实际setpoint/native CSV身份。
 */
inline Json proposed_approach_record(const ProposedApproachTrial & t,const ProposedApproach & controller,
  const FrozenVerticalInput & feedback,const Json & receipt,bool committed,bool adopted,std::uint64_t before,
  std::uint64_t after,double actual_adopt_time,const TerminalNominalControl & actual_control)
{
  using proposed_detail::number;using proposed_detail::vector;using proposed_detail::three;
  const auto & i=t.instantaneous_input;const auto & s=t.setpoint;const auto & b=feedback.body;
  Json value={{"schema","observed_static_proposed_approach_trial_v1"},{"now",number(t.now)},{"admitted",t.admitted},{"reason",t.reason},
    {"source_identity",nullptr},{"instant",{{"satisfied",t.instantaneous.conditions_currently_satisfied},{"reject_reasons",t.instantaneous.reject_reasons},
      {"source_height_m",number(t.source_height)},{"input",{{"visual_fresh",i.visual_fresh},{"visual_age_s",number(i.visual_age_s)},
        {"estimate_valid",i.estimate_valid},{"prediction_valid",i.prediction_valid},{"horizontal_error_m",number(i.horizontal_error_m)},
        {"horizontal_relative_speed_mps",number(i.horizontal_relative_speed_mps)},{"deck_roll_rad",number(i.deck_roll_rad)},
        {"deck_pitch_rad",number(i.deck_pitch_rad)},{"relative_height_m",number(i.relative_height_m)},{"now_s",number(i.now_s)}}}}},
    {"reference_before",{{"initialized",t.reference_initialized},{"height_reference_m",t.reference_before}}},{"reference_trial",nullptr},
    {"reference_after",{{"initialized",controller.initialized()},{"height_reference_m",controller.reference()}}},{"committed",committed},
    {"previous",vector(TerminalNominalModel::pack_control(t.previous))},{"requested",vector(TerminalNominalModel::pack_control(t.requested))},
    {"projected",vector(TerminalNominalModel::pack_control(t.projected))},{"governed",vector(TerminalNominalModel::pack_control(t.governed))},
    {"body",{{"position",vector(b.position_ned_m)},{"velocity",vector(b.velocity_ned_mps)},{"acceleration",vector(b.acceleration_ned_mps2)},
      {"q_wxyz",{b.orientation_body_to_ned.w(),b.orientation_body_to_ned.x(),b.orientation_body_to_ned.y(),b.orientation_body_to_ned.z()}}}},
    {"setpoint",{{"position",three(s.position)},{"velocity",three(s.velocity)},{"acceleration",three(s.acceleration)},{"yaw",number(s.yaw)}}},
    {"native_output",nullptr},{"input90",t.prepared?proposed_detail::packed(*t.prepared):Json(nullptr)},
    {"coverage",proposed_detail::coverage(t)},{"adoption",{{"accepted",adopted},{"before_sequence",before},{"sequence",after},
      {"actual_time",number(actual_adopt_time)},{"control",vector(TerminalNominalModel::pack_control(actual_control))}}}};
  if(receipt.is_object()) {
    Json identity;for(const char * key:{"epoch","sequence","origin_s","observation_time_s","artifact_sha256","proof_prefix_sha256"}) {identity[key]=receipt.at(key);}
    value["source_identity"]=identity;value["tick"]=receipt.at("sequence");
    if(receipt.contains("receipt_path")) {value["source_receipt_path"]=receipt.at("receipt_path");}
  }
  if(t.release_compatible){value["reference_policy"]="observed_release_compatible_approach_v1";}
  if(t.vertical) {value["reference_trial"]={{"height_reference_m",t.vertical->height_reference_m},
    {"vertical_reference_velocity_ned_mps",t.vertical->vertical_reference_velocity_ned_mps},{"phase",int(t.vertical->phase)},
    {"reached_test_height",t.vertical->reached_test_height}};}
  if(t.native_output) {const auto & n=*t.native_output;value["native_output"]={{"local_v",{n.local.vx,n.local.vy,n.local.vz}},
    {"local_acceleration",three(n.local.acceleration)},{"local_thrust",three(n.local.thrust)},
    {"attitude_q",{n.attitude.q_d[0],n.attitude.q_d[1],n.attitude.q_d[2],n.attitude.q_d[3]}},
    {"rate",vector(n.body_rate_frd_radps)},{"thrust",n.collective_thrust_n}};}
  return value;
}
}
