// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "frozen_baseline_bridge.hpp"
#include "frozen_source_profiles.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
FrozenBaselineBridge::FrozenBaselineBridge(TrackingControlMode mode)
: mode_(mode), tracking_(frozen_source_profiles::tracking(mode)),
  fallback_([mode]() {
      auto p = frozen_source_profiles::tracking(mode);
      p.mode = TrackingControlMode::kPredictedPositionVelocityFeedforward; return p;
    }()), reference_(frozen_source_profiles::reference())
{
  if (mode != TrackingControlMode::kPredictedPositionVelocityFeedforward &&
    mode != TrackingControlMode::kRelativeMpc &&
    mode != TrackingControlMode::kPredictionInformedReferenceMpc)
  {
    throw std::invalid_argument("unsupported frozen baseline mode");
  }
  if (mode != TrackingControlMode::kPredictedPositionVelocityFeedforward) {
    mpc_ = std::make_unique<RelativeMpcController>(frozen_source_profiles::mpc());
    if (!mpc_->initialize()) {throw std::runtime_error("original frozen MPC initialization failed");}
  }
}

void FrozenBaselineBridge::reset()
{
  tracking_.reset(); fallback_.reset(); previous_control_.setZero();
  if (mpc_) {mpc_->reset();}
}

std::optional<FrozenBaselineOutput> FrozenBaselineBridge::update(const FrozenBaselineInput & input)
{
  const auto fail = [this]() -> std::optional<FrozenBaselineOutput> {reset(); return std::nullopt;};
  const auto native_finite = [](double x) {
      return std::isfinite(x) && std::abs(x) <= std::numeric_limits<float>::max();
    };
  if (!native_finite(input.vertical_target_z_ned_m) || !native_finite(input.yaw_rad) ||
    (input.vertical_velocity_ned_mps && !native_finite(*input.vertical_velocity_ned_mps)) ||
    !std::isfinite(input.tracking.dt_s) || input.tracking.dt_s <= 0.0 ||
    input.tracking.dt_s > .05 || static_cast<float>(input.tracking.dt_s) <= 0.f)
  {
    return fail();
  }
  auto tracking_input = input.tracking;
  if (mode_ == TrackingControlMode::kPredictionInformedReferenceMpc) {
    tracking_input.prediction_informed_position_xy.reset();
    const auto reference = reference_.evaluate(
      {tracking_input.uav_position_xy, input.prediction});
    if (reference.valid) {tracking_input.prediction_informed_position_xy = reference.reference_xy_ned;}
  }
  const auto primary = tracking_.compute(tracking_input);
  if (!primary) {return fail();}
  // 原node每周期并行更新rule，terminal切换时不能从零临时建立另一个FF历史。
  const auto fallback = mpc_ ? fallback_.compute(tracking_input) : std::nullopt;
  FrozenBaselineOutput output;
  output.horizontal = *primary;
  if (mpc_) {
    RelativeMpcInput mpc_input;
    mpc_input.previous_control_xy = previous_control_; mpc_input.dt_s = input.tracking.dt_s;
    if (tracking_input.estimated_state && tracking_input.uav_velocity_xy) {
      mpc_input.relative_state.head<2>() =
        tracking_input.estimated_state->position_ned.head<2>() - tracking_input.uav_position_xy;
      mpc_input.relative_state.tail<2>() =
        tracking_input.estimated_state->velocity_ned.head<2>() - *tracking_input.uav_velocity_xy;
      mpc_input.deck_velocity_xy = tracking_input.estimated_state->velocity_ned.head<2>();
      mpc_input.deck_acceleration_xy = primary->estimated_deck_acceleration_xy;
    } else {mpc_input.relative_state.x() = std::numeric_limits<double>::quiet_NaN();}
    if (input.terminal_phase) {
      output.mpc.status = RelativeMpcStatus::kTerminalPhaseDisengaged;
      output.mpc.solver_status = relative_mpc_status_name(output.mpc.status);
      output.mpc.fallback_reason = "terminal_rule_based_tracking";
      output.mpc.fallback_required = false;
      output.mpc.current_relative_state = mpc_input.relative_state.allFinite() ?
        mpc_input.relative_state : Eigen::Vector4d::Zero();
      output.terminal_disengaged = true;
    } else {output.mpc = mpc_->solve(mpc_input);}
    if (RelativeMpcController::acceleration_feedforward_allowed(
        output.mpc.success && output.mpc.first_control_xy.allFinite(), input.terminal_phase))
    {
      previous_control_ = output.mpc.first_control_xy;
    } else {
      previous_control_.setZero(); mpc_->reset();
      // 原node在parallel rule无效时保留有效primary；禁止构造假rule指令。
      if (fallback) {output.horizontal = *fallback; output.selected_rule_fallback = true;}
    }
  }
  output.setpoint = PositionControl::empty_trajectory_setpoint;
  const auto & h = output.horizontal;
  for (int i = 0; i < 2; ++i) {
    if (!native_finite(h.position_target_xy[i]) ||
      (h.velocity_feedforward_xy && !native_finite((*h.velocity_feedforward_xy)[i])))
    {
      return fail();
    }
    output.setpoint.position[i] = static_cast<float>(h.position_target_xy[i]);
    if (h.velocity_feedforward_xy) {
      output.setpoint.velocity[i] = static_cast<float>((*h.velocity_feedforward_xy)[i]);
    }
    if (mpc_ && RelativeMpcController::acceleration_feedforward_allowed(
        output.mpc.success && output.mpc.first_control_xy.allFinite(), input.terminal_phase))
    {
      output.setpoint.acceleration[i] = static_cast<float>(output.mpc.first_control_xy[i]);
    }
  }
  output.setpoint.position[2] = static_cast<float>(input.vertical_target_z_ned_m);
  if (input.vertical_velocity_ned_mps) {
    output.setpoint.velocity[2] = static_cast<float>(*input.vertical_velocity_ned_mps);
  }
  output.setpoint.yaw = static_cast<float>(input.yaw_rad);
  return output;
}
}  // namespace aruco_precision_landing_cpp
