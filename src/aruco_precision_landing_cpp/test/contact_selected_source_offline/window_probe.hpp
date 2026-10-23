// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "window_adapter.hpp"
#include "../contact_general_window_offline/general_opportunity_input.hpp"
#include "../runtime_control_ownership_test_fixture.hpp"
namespace aruco_precision_landing_cpp::selected_qualified_source
{
/**
 * @brief 独立输入探针实际执行原四态任务/owner；每次重建，仅用于源资格负例。
 * @note 不推进plant、不连续执行任务，不代表5m mission或WAIT闭环成功。
 */
inline ContactWindowEvaluation probe(ContactWindowInput input)
{
  const double now = input.forecast.initial.now_s; const auto epoch = input.forecast.packet.epoch;
  RuntimeControlOwnershipStateMachine owner(ownership_test::synthetic_limits());
  std::uint64_t seq = 0;
  const auto at = [&](double t) {return RuntimeClock{t, epoch, ++seq, false};};
  if (!owner.start_approach(at(now - .003))) {throw std::runtime_error(owner.last_rejection_reason());}
  auto c = at(now - .002); owner.observe_vehicle_state({ownership_test::signal(c)}, c);
  c = at(now - .002); owner.observe_heartbeat(ownership_test::signal(c), c);
  c = at(now - .002); owner.observe_recovery_source(ownership_test::signal(c), c);
  c = at(now - .002); owner.observe_feedback(ownership_test::feedback(true, c), c);
  c = at(now - .002); owner.set_terminal_ready(ownership_test::readiness(c), c);
  input.reference = ownership_test::reference(now - .001, epoch);
  auto previous = ownership_test::command(now - .001, 0, epoch);
  previous.source_time_s = now - .001;
  previous.normalized_thrust = input.forecast.request.previous_control.collective_thrust_n / 30.;
  for (int j = 0; j < 3; ++j) {
    previous.body_rate_frd_rad_s[j] = input.forecast.request.previous_control.body_rate_sp_frd_radps[j];
  }
  if (!owner.freeze_previous_command(previous, input.reference, at(now - .001))) {
    throw std::runtime_error(owner.last_rejection_reason());
  }
  ContactWindowTask task(epoch, {2, .5, .8, now + 2., 30., "isolated_source_probe_not_mission"},
    ContactPredictionPurpose::kOfflineSimulationJoint, kProof);
  input.forecast.initial.expected_generation = task.generation();
  input.reference.sample_time_s = now;
  return task.evaluate(input, owner, at(now));
}
}  // namespace aruco_precision_landing_cpp::selected_qualified_source
