// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/px4_ros_time_mapper.hpp"

#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{

Px4RosTimeMapper::Px4RosTimeMapper(const Px4RosTimeMapperParameters & parameters)
: parameters_(parameters)
{
  if (!std::isfinite(parameters_.clock_offset_filter_gain) ||
    parameters_.clock_offset_filter_gain <= 0.0 ||
    parameters_.clock_offset_filter_gain > 1.0)
  {
    throw std::invalid_argument("clock_offset_filter_gain must be within (0, 1]");
  }
  if (!std::isfinite(parameters_.max_clock_offset_jump_s) ||
    parameters_.max_clock_offset_jump_s <= 0.0)
  {
    throw std::invalid_argument("max_clock_offset_jump_s must be finite and positive");
  }
}

std::optional<Px4RosTimeMapping> Px4RosTimeMapper::update(
  std::uint64_t sample_timestamp_us,
  std::uint64_t sync_timestamp_us,
  double receipt_time_s)
{
  if (sample_timestamp_us == 0U || sync_timestamp_us == 0U ||
    !std::isfinite(receipt_time_s) || receipt_time_s <= 0.0)
  {
    return std::nullopt;
  }

  bool history_reset_required = false;
  if (have_last_observation_) {
    const bool ros_time_reset = receipt_time_s < last_receipt_time_s_;
    const bool px4_time_reset = sync_timestamp_us < last_sync_timestamp_us_;
    if (ros_time_reset || px4_time_reset) {
      reset();
      history_reset_required = true;
    } else if (sync_timestamp_us == last_sync_timestamp_us_) {
      return std::nullopt;
    }
  }

  const double observed_offset_s =
    receipt_time_s - static_cast<double>(sync_timestamp_us) * 1.0e-6;
  if (!std::isfinite(observed_offset_s)) {
    return std::nullopt;
  }

  if (!have_filtered_offset_) {
    filtered_offset_s_ = observed_offset_s;
    have_filtered_offset_ = true;
  } else {
    const double offset_error_s = observed_offset_s - filtered_offset_s_;
    if (std::abs(offset_error_s) > parameters_.max_clock_offset_jump_s) {
      filtered_offset_s_ = observed_offset_s;
      history_reset_required = true;
    } else {
      filtered_offset_s_ += parameters_.clock_offset_filter_gain * offset_error_s;
    }
  }

  last_receipt_time_s_ = receipt_time_s;
  last_sync_timestamp_us_ = sync_timestamp_us;
  have_last_observation_ = true;

  const double sample_time_s =
    static_cast<double>(sample_timestamp_us) * 1.0e-6 + filtered_offset_s_;
  if (!std::isfinite(sample_time_s) || sample_time_s <= 0.0) {
    return std::nullopt;
  }
  return Px4RosTimeMapping{
    sample_time_s, filtered_offset_s_, history_reset_required};
}

void Px4RosTimeMapper::reset()
{
  filtered_offset_s_ = 0.0;
  last_receipt_time_s_ = 0.0;
  last_sync_timestamp_us_ = 0U;
  have_filtered_offset_ = false;
  have_last_observation_ = false;
}

Px4RosTimeMapperState Px4RosTimeMapper::state() const
{
  return Px4RosTimeMapperState{
    filtered_offset_s_, last_receipt_time_s_, last_sync_timestamp_us_,
    have_filtered_offset_, have_last_observation_};
}

void Px4RosTimeMapper::restore_state_for_replay(const Px4RosTimeMapperState & state)
{
  if (state.have_filtered_offset != state.have_last_observation) {
    throw std::invalid_argument("PX4/ROS mapper replay state flags must agree");
  }
  if (!state.have_last_observation) {
    reset();
    return;
  }
  if (!std::isfinite(state.filtered_offset_s) ||
    !std::isfinite(state.last_receipt_time_s) || state.last_receipt_time_s <= 0.0 ||
    state.last_sync_timestamp_us == 0U)
  {
    throw std::invalid_argument("PX4/ROS mapper replay state is invalid");
  }

  filtered_offset_s_ = state.filtered_offset_s;
  last_receipt_time_s_ = state.last_receipt_time_s;
  last_sync_timestamp_us_ = state.last_sync_timestamp_us;
  have_filtered_offset_ = true;
  have_last_observation_ = true;
}

}  // namespace aruco_precision_landing_cpp
