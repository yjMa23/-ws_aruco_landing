// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_GENERAL_WINDOW_OFFLINE__GENERAL_OPPORTUNITY_INPUT_HPP_
#define CONTACT_GENERAL_WINDOW_OFFLINE__GENERAL_OPPORTUNITY_INPUT_HPP_
#include <algorithm>
#include "aruco_precision_landing_cpp/contact_window_task.hpp"

namespace aruco_precision_landing_cpp
{
/** @brief 原预测覆盖内的待求解endpoint，Accepted不表示可达或接触安全。 */
struct ContactOpportunityInput
{
  ContactPredictionStatus status{ContactPredictionStatus::kInvalidInput};
  std::string reason;
  std::vector<double> times_s;
};
/**
 * @brief 从原完整预测与可信时域生成全部精确未来coarse endpoint，不读取GT标签或运动相位。
 * @param input 原immutable同tick forecast，时钟s/NED/四渠道scope沿guard合同。
 * @param now_s 当前同域物理时刻s，必须等于request/initial时刻。
 * @param purpose 明确消费域；当前runtime仍由原guard拒绝，不能转标仿真经验校准。
 * @param expected_derived_proof_sha256 已验证loader绑定的新仿真proof；旧域默认空。
 * @param offline_validator bounded用途的独立当前receipt验证器；旧域必须为空。
 * @return 非法入口无端点；Accepted可为空，非空仍须实际binder/coverage/owner/deadline验证。
 * @note 单周期延迟不在此入口域；无控制、history或plant副作用。
 */
inline ContactOpportunityInput generate_contact_opportunities(
  const ContactWindowInput & input, double now_s, ContactPredictionPurpose purpose,
  std::string expected_derived_proof_sha256 = {}, ContactOfflinePredictionValidator offline_validator = {})
{
  ContactOpportunityInput out;const auto & f=input.forecast;const auto & r=f.request;
  const auto & p=f.packet;const auto & a=f.initial;
  const double radius=a.relative_clock_error_s+a.contact_time_error_s;
  if (!TerminalNmpcSolver::validate_request(r,&out.reason) || r.initial_node_index!=0 ||
    r.request_time_s!=now_s || a.now_s!=now_s || a.epoch!=r.expected_epoch ||
    a.source_sequence!=p.sequence || !std::isfinite(radius) ||
    !std::isfinite(a.relative_clock_error_s) || !std::isfinite(a.contact_time_error_s) ||
    a.relative_clock_error_s<0 || a.contact_time_error_s<0)
  {out.reason="invalid current opportunity input: "+out.reason;return out;}
  if ((p.clock!=ContactPredictionClock::kSynthetic && p.clock!=ContactPredictionClock::kRos) ||
    (purpose!=ContactPredictionPurpose::kOfflineKnownSynthetic && purpose!=ContactPredictionPurpose::kRuntime &&
    !contact_prediction_uses_simulation_source(purpose)))
  {out.reason="unknown prediction clock or purpose";return out;}
  const bool bounded=purpose==ContactPredictionPurpose::kOfflineObservedBounded;
  if ((bounded && (!expected_derived_proof_sha256.empty() || !offline_validator)) ||
    (!bounded && offline_validator) ||
    (contact_prediction_uses_simulation_source(purpose) && !bounded &&
    !ContactPredictionGuard::registered_simulation_derived_proof(expected_derived_proof_sha256)) ||
    (!contact_prediction_uses_simulation_source(purpose) && !expected_derived_proof_sha256.empty()))
  {out.status=ContactPredictionStatus::kScopeNotQualified;out.reason="unregistered derived proof or purpose";return out;}
  ContactPredictionGuard guard(r.expected_epoch,p.clock,purpose,std::move(expected_derived_proof_sha256),std::move(offline_validator));
  out.status=guard.ingest(p,now_s,&out.reason);
  if(out.status!=ContactPredictionStatus::kAccepted){return out;}
  double horizon=p.points.back().mean.relative_time_s;
  for(const auto & channel:p.channels){horizon=std::min(horizon,channel.trusted_horizon_s);}
  double last=-INFINITY;
  for(const auto & point:f.points){
    if(point.point_index>=p.points.size() || !std::isfinite(point.time_s) || point.time_s<=last ||
      point.time_s!=p.origin_time_s+p.points[point.point_index].mean.relative_time_s)
    {out.status=ContactPredictionStatus::kCoverageMissing;out.reason="invalid exact rollout source mapping";return out;}
    last=point.time_s;
  }
  for(std::size_t k=1;k<r.trajectory.node_times_s.size();++k){
    const double t=r.trajectory.epoch_origin_s+r.trajectory.node_times_s[k];
    const bool source=std::any_of(f.points.begin(),f.points.end(),[t](const auto & point){return point.time_s==t;});
    if(source && t>now_s && now_s-p.origin_time_s-radius>=0 && t-p.origin_time_s+radius<=horizon){out.times_s.push_back(t);}
  }
  out.reason=out.times_s.empty()?"no future endpoint in trusted source coverage":"covered endpoints require actual feasibility solve";
  return out;
}
}  // namespace aruco_precision_landing_cpp
#endif
