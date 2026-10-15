// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "frozen_baseline_vertical_task.hpp"
#include "frozen_vertical_profiles.hpp"
#include "frozen_source_profiles.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace aruco_precision_landing_cpp
{
FrozenBaselineVerticalTask::FrozenBaselineVerticalTask(
  TrackingControlMode mode, bool synthetic_descent, bool synthetic_final)
: horizontal_(mode), predictor_(frozen_source_profiles::motion()),
  window_(frozen_vertical_profiles::window()), descent_(frozen_vertical_profiles::descent()),
  final_(frozen_vertical_profiles::final()), detector_(frozen_vertical_profiles::detector()),
  descent_enabled_(synthetic_descent || frozen_vertical_profiles::descent_enabled),
  final_enabled_(synthetic_final || frozen_vertical_profiles::final_enabled)
{}

FrozenVerticalOutput FrozenBaselineVerticalTask::update(const FrozenVerticalInput & in)
{
  FrozenVerticalOutput out; out.before = state_;
  const double dt = in.horizontal.tracking.dt_s;
  if (in.manual_abort || !in.body.position_ned_m.allFinite() || !in.body.velocity_ned_mps.allFinite() ||
    !in.body.acceleration_ned_mps2.allFinite() || !in.body.orientation_body_to_ned.coeffs().allFinite() ||
    std::abs(in.body.orientation_body_to_ned.squaredNorm() - 1.0) > 1e-8 ||
    in.body.position_ned_m.cwiseAbs().maxCoeff() > std::numeric_limits<float>::max() ||
    !std::isfinite(in.horizontal.yaw_rad) || std::abs(in.horizontal.yaw_rad) > std::numeric_limits<float>::max() ||
    !std::isfinite(in.now_s) || !std::isfinite(dt) || dt <= 0.0 || dt > .05 ||
    (have_time_ && (in.now_s <= previous_time_ || std::abs(in.now_s - previous_time_ - dt) > 1e-9)))
  {
    state_ = FrozenVerticalState::Abort; horizontal_.reset();
  }
  if (state_ == FrozenVerticalState::Abort || state_ == FrozenVerticalState::ContactHandoff) {
    out.after = state_; return out;
  }
  previous_time_ = in.now_s; have_time_ = true;
  if (!have_target_) {
    target_position_.head<2>() = in.body.position_ned_m.head<2>();
    target_position_.z() = -frozen_vertical_profiles::rendezvous_height; have_target_ = true;
  }
  auto h = in.horizontal;
  h.tracking.uav_position_xy = in.body.position_ned_m.head<2>();
  h.tracking.uav_velocity_xy = in.body.velocity_ned_mps.head<2>();
  h.tracking.current_target_xy = target_position_.head<2>();
  const auto & estimate = h.tracking.estimated_state;
  const auto predicted = estimate ? predictor_.predict(*estimate, in.estimator_state_age_s) : std::nullopt;
  h.tracking.predicted_position_xy = predicted ?
    std::optional<Eigen::Vector2d>(predicted->position_ned.head<2>()) : std::nullopt;
  const bool valid = estimate && estimate->position_ned.allFinite() && estimate->velocity_ned.allFinite() &&
    estimate->covariance.allFinite() && std::isfinite(estimate->sample_time_s);
  const double height = valid ? estimate->position_ned.z() - in.body.position_ned_m.z() :
    std::numeric_limits<double>::quiet_NaN();
  if (state_ != FrozenVerticalState::Track) {
    LandingWindowInput w; w.visual_fresh = h.tracking.visual_fresh; w.visual_age_s = h.tracking.estimate_age_s;
    w.estimate_valid = valid; w.prediction_valid = predicted.has_value(); w.now_s = in.now_s;
    w.horizontal_error_m = valid ? (estimate->position_ned.head<2>() - h.tracking.uav_position_xy).norm() : INFINITY;
    w.horizontal_relative_speed_mps = valid ? (estimate->velocity_ned.head<2>() - *h.tracking.uav_velocity_xy).norm() : INFINITY;
    w.relative_height_m = height;
    const bool attitude_fresh = std::isfinite(in.attitude_age_s) && in.attitude_age_s >= 0.0 &&
      in.attitude_age_s <= frozen_vertical_profiles::window().max_visual_age_s;
    w.deck_roll_rad = attitude_fresh ? in.deck_roll_rad : NAN;
    w.deck_pitch_rad = attitude_fresh ? in.deck_pitch_rad : NAN;
    out.window = window_.update(w);
  }
  auto land = in.land_status; land.sample_time_s = in.now_s;
  land.visual_height_valid = valid; land.visual_height_age_s = h.tracking.estimate_age_s;
  land.relative_height_m = height; land.uav_vertical_velocity_mps = in.body.velocity_ned_mps.z();
  land.relative_horizontal_speed_valid = valid;
  land.relative_horizontal_speed_mps = valid ? (estimate->velocity_ned.head<2>() - *h.tracking.uav_velocity_xy).norm() : NAN;
  land.relative_vertical_speed_valid = in.deck_vertical_velocity_ned_mps && std::isfinite(*in.deck_vertical_velocity_ned_mps);
  land.relative_vertical_velocity_mps = land.relative_vertical_speed_valid ?
    *in.deck_vertical_velocity_ned_mps - in.body.velocity_ned_mps.z() : NAN;
  land.terminal_contact_geometry_valid = false; land.minimum_skid_clearance_m = NAN;
  // 原control_timer先执行任务，后更新检测器；当前控制仅消费上一周期证据。
  out.touchdown = previous_touchdown_;
  if (out.touchdown.confirmed_latched) {
    state_ = FrozenVerticalState::ContactHandoff; horizontal_.reset(); out.after = state_; return out;
  }
  h.terminal_phase = state_ == FrozenVerticalState::Final || state_ == FrozenVerticalState::Candidate;
  h.vertical_target_z_ned_m = target_position_.z(); h.vertical_velocity_ned_mps.reset();
  out.horizontal = horizontal_.update(h);
  if (!out.horizontal) {
    // 原node的set_target清所有前馈；禁止将上一次速度/加速度作为新的hold输出。
    auto hold = PositionControl::empty_trajectory_setpoint;
    for (int j = 0; j < 3; ++j) {hold.position[j] = static_cast<float>(target_position_[j]);}
    const bool relative = state_ == FrozenVerticalState::Descend || state_ == FrozenVerticalState::TestHeight ||
      state_ == FrozenVerticalState::Final || state_ == FrozenVerticalState::Candidate ||
      state_ == FrozenVerticalState::Recover || (state_ == FrozenVerticalState::Wait && descent_.initialized());
    if (!relative) {
      target_position_.z() = -frozen_vertical_profiles::rendezvous_height;
      hold.position[2] = static_cast<float>(target_position_.z());
    }
    hold.yaw = static_cast<float>(h.yaw_rad);
    out.setpoint = hold; out.held_latest_position = true;
  } else {
    auto sp = out.horizontal->setpoint; double z = -frozen_vertical_profiles::rendezvous_height;
    std::optional<double> ref_velocity;
    const bool start = state_ == FrozenVerticalState::Wait && descent_enabled_ && !locked_ && out.window.window_open;
    if (state_ == FrozenVerticalState::Descend || state_ == FrozenVerticalState::TestHeight ||
      state_ == FrozenVerticalState::Recover || start ||
      (state_ == FrozenVerticalState::Wait && descent_enabled_ && descent_.initialized()))
    {
      const auto hard = landing_window_reason_mask(LandingWindowRejectReason::kEstimateInvalid) |
        landing_window_reason_mask(LandingWindowRejectReason::kPredictionInvalid) |
        landing_window_reason_mask(LandingWindowRejectReason::kRelativeHeight) |
        landing_window_reason_mask(LandingWindowRejectReason::kInvalidTime);
      out.descent = descent_.update({height, out.window.window_open, valid && predicted.has_value(),
        state_ == FrozenVerticalState::Recover || (!h.tracking.visual_fresh && in.short_visual_loss) ||
        (out.window.reject_reasons & hard) != 0U, dt});
      if (out.descent) {
        height_reference_ = out.descent->height_reference_m; z = predicted->position_ned.z() - height_reference_;
        ref_velocity = out.descent->vertical_reference_velocity_ned_mps;
      } else {z = target_position_.z();}
    } else if (h.terminal_phase) {
      const auto mask = landing_window_reason_mask(LandingWindowRejectReason::kRelativeHeight);
      const bool allowed = (out.window.reject_reasons & ~mask) == 0U &&
        height_reference_ <= frozen_vertical_profiles::final().terminal_descent_entry_height_m &&
        height <= frozen_vertical_profiles::final().contact_slowdown_height_m;
      out.final = final_.update({height, height_reference_, final_enabled_, valid && h.tracking.visual_fresh,
        out.window.window_open, allowed, out.touchdown.status, dt});
      if (out.final && predicted) {
        height_reference_ = out.final->relative_height_reference_m; z = predicted->position_ned.z() - height_reference_;
        ref_velocity = out.final->vertical_reference_velocity_ned_mps;
      } else {z = target_position_.z();}
    }
    if (!std::isfinite(z) || std::abs(z) > std::numeric_limits<float>::max()) {
      state_ = FrozenVerticalState::Abort; horizontal_.reset(); out.after = state_; return out;
    }
    sp.position[2] = static_cast<float>(z);
    if (frozen_vertical_profiles::vertical_enabled && ref_velocity && land.relative_vertical_speed_valid) {
      sp.velocity[2] = static_cast<float>(std::clamp(frozen_vertical_profiles::vertical_gain *
        *in.deck_vertical_velocity_ned_mps + *ref_velocity,
        -frozen_vertical_profiles::vertical_limit, frozen_vertical_profiles::vertical_limit));
    }
    target_position_.head<2>() = out.horizontal->horizontal.position_target_xy;
    target_position_.z() = z; out.setpoint = sp;
    if (state_ == FrozenVerticalState::Track) {
      state_ = FrozenVerticalState::Wait; window_.reset(); descent_.reset();
    } else if (start && out.descent) {state_ = FrozenVerticalState::Descend;}
    else if (out.descent) {
      if (state_ == FrozenVerticalState::Recover && out.descent->phase == RelativeDescentPhase::kPaused &&
        height_reference_ >= frozen_vertical_profiles::descent().recovery_height_m)
      {
        state_ = FrozenVerticalState::Wait; locked_ = true; window_.reset();
      } else if (state_ == FrozenVerticalState::TestHeight && final_enabled_ &&
        out.descent->phase == RelativeDescentPhase::kTestHeightHold && out.window.window_open)
      {
        state_ = FrozenVerticalState::Final; final_.reset();
      } else if (out.descent->phase == RelativeDescentPhase::kRecovering) {state_ = FrozenVerticalState::Recover;}
      else if (state_ == FrozenVerticalState::Descend && out.descent->phase == RelativeDescentPhase::kTestHeightHold) {
        state_ = FrozenVerticalState::TestHeight;
      }
    } else if (out.final) {
      if (out.final->phase == FinalDescentPhase::kRecoveryRequested) {state_ = FrozenVerticalState::Recover;}
      else if (out.final->phase == FinalDescentPhase::kCandidateHold) {state_ = FrozenVerticalState::Candidate;}
      else if (out.final->phase == FinalDescentPhase::kDescending) {state_ = FrozenVerticalState::Final;}
    }
  }
  land.state_allows_touchdown_detection = state_ == FrozenVerticalState::TestHeight ||
    state_ == FrozenVerticalState::Final || state_ == FrozenVerticalState::Candidate;
  land.terminal_descent_active = final_.initialized() && height_reference_ <= frozen_vertical_profiles::final().contact_slowdown_height_m;
  land.terminal_command_complete = land.terminal_descent_active && height_reference_ <= frozen_vertical_profiles::final().minimum_command_height_m + 1e-6;
  land.relative_height_reference_m = final_.initialized() ? height_reference_ : NAN;
  previous_touchdown_ = detector_.update(land); out.detector_after_control = previous_touchdown_;
  out.after = state_; out.reentry_locked = locked_; out.height_reference_m = height_reference_;
  return out;
}
}  // namespace aruco_precision_landing_cpp
