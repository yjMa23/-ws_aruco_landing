// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/coordinate_transform.hpp"
#include "aruco_precision_landing_cpp/deck_motion_estimator.hpp"
#include "aruco_precision_landing_cpp/px4_ros_time_mapper.hpp"
#include "aruco_precision_landing_cpp/vehicle_pose_history.hpp"

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace aruco_precision_landing_cpp
{
namespace
{

struct ReplayConfig
{
  VehiclePoseHistoryParameters history;
  Px4RosTimeMapperParameters time_mapper;
  Pose3d body_camera_pose;
  DeckMotionEstimatorParameters estimator;
};

struct ReplayState
{
  std::unique_ptr<VehiclePoseHistory> history;
  std::unique_ptr<Px4RosTimeMapper> time_mapper;
  std::unique_ptr<DeckMotionEstimator> estimator;
  ReplayConfig config;
};

bool finite_quaternion(const Eigen::Quaterniond & q)
{
  return std::isfinite(q.w()) && std::isfinite(q.x()) &&
         std::isfinite(q.y()) && std::isfinite(q.z()) && q.norm() > 1.0e-9;
}

bool read_config(std::istringstream & stream, ReplayConfig & config)
{
  auto & p = config.estimator;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double qw = 1.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  if (!(stream >> config.history.history_duration_s >> config.history.max_endpoint_hold_s >>
    config.time_mapper.clock_offset_filter_gain >> config.time_mapper.max_clock_offset_jump_s >>
    tx >> ty >> tz >> qw >> qx >> qy >> qz >>
    p.linear_jerk_std_mps3 >> p.angular_jerk_std_radps3 >>
    p.measurement_horizontal_std_m >> p.measurement_vertical_std_m >>
    p.measurement_orientation_std_rad >> p.initial_position_std_m >>
    p.initial_velocity_std_mps >> p.initial_acceleration_std_mps2 >>
    p.initial_orientation_std_rad >> p.initial_angular_velocity_std_radps >>
    p.initial_angular_acceleration_std_radps2 >> p.minimum_sample_dt_s >>
    p.maximum_sample_dt_s >> p.reinitialize_gap_s >>
    p.position_innovation_gate_mahalanobis >>
    p.orientation_innovation_gate_mahalanobis >>
    p.minimum_upward_normal_component >> p.prediction_sample_period_s >>
    p.trusted_prediction_horizon_s >> p.maximum_prediction_horizon_s >>
    p.kinematic_fit_window_s))
  {
    return false;
  }
  config.body_camera_pose.translation = Eigen::Vector3d{tx, ty, tz};
  config.body_camera_pose.rotation = Eigen::Quaterniond{qw, qx, qy, qz};
  return finite_quaternion(config.body_camera_pose.rotation);
}

void emit_prediction(std::size_t index, double publish_time_s, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  const auto prediction = state.estimator->predict(publish_time_s);
  if (!estimate.has_value() || !prediction.has_value() || prediction->points.empty()) {
    std::cout << "P\t" << index << "\t0\n";
    return;
  }

  const auto & point = prediction->points.front();
  std::cout << std::setprecision(17)
            << "P\t" << index << "\t1\t" << estimate->sample_time_s;
  for (const double value : {
      point.position_ned_m.x(), point.position_ned_m.y(), point.position_ned_m.z(),
      point.orientation_deck_to_ned.w(), point.orientation_deck_to_ned.x(),
      point.orientation_deck_to_ned.y(), point.orientation_deck_to_ned.z(),
      point.velocity_ned_mps.x(), point.velocity_ned_mps.y(), point.velocity_ned_mps.z(),
      point.acceleration_ned_mps2.x(), point.acceleration_ned_mps2.y(),
      point.acceleration_ned_mps2.z(),
      point.angular_velocity_ned_radps.x(), point.angular_velocity_ned_radps.y(),
      point.angular_velocity_ned_radps.z(),
      point.angular_acceleration_ned_radps2.x(), point.angular_acceleration_ned_radps2.y(),
      point.angular_acceleration_ned_radps2.z()})
  {
    std::cout << '\t' << value;
  }
  std::cout << '\n';
}

/**
 * @brief 只读输出当前 acceleration covariance，供 frozen replay 离线 confidence 诊断。
 *
 * 只调用 const `estimate()`，不推进 estimator/history/time mapper，也不改变后续 PREDICT。
 */
void emit_covariance(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "C\t" << index << "\t0\n";
    return;
  }

  std::cout << std::setprecision(17)
            << "C\t" << index << "\t1\t" << estimate->sample_time_s;
  for (int row = 6; row < 9; ++row) {
    for (int column = 6; column < 9; ++column) {
      std::cout << '\t' << estimate->translation_covariance(row, column);
    }
  }
  for (int row = 6; row < 9; ++row) {
    for (int column = 6; column < 9; ++column) {
      std::cout << '\t' << estimate->rotation_covariance(row, column);
    }
  }
  std::cout << '\n';
}

/**
 * @brief 只读输出当前完整 9x9 translation/rotation covariance，供 Phase-B horizon calibration。
 *
 * 该 query 只调用 const `estimate()`，不推进 estimator/history/time mapper，也不改变
 * production prediction。现有 `COVARIANCE` acceleration-block 协议保持不变。
 */
void emit_state_covariance(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "V\t" << index << "\t0\n";
    return;
  }

  std::cout << std::setprecision(17)
            << "V\t" << index << "\t1\t" << estimate->sample_time_s;
  for (int row = 0; row < 9; ++row) {
    for (int column = 0; column < 9; ++column) {
      std::cout << '\t' << estimate->translation_covariance(row, column);
    }
  }
  for (int row = 0; row < 9; ++row) {
    for (int column = 0; column < 9; ++column) {
      std::cout << '\t' << estimate->rotation_covariance(row, column);
    }
  }
  std::cout << '\n';
}

/**
 * @brief 只读输出 translation covariance 来源，供 frozen replay regime 诊断。
 *
 * query 只读取 estimator 当前状态，不调用 update/predict，也不触碰 time mapper。
 */
void emit_regime(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "G\t" << index << "\t0\n";
    return;
  }
  const bool fit_valid = state.estimator->translation_fit_valid();
  std::cout << std::setprecision(17)
            << "G\t" << index << "\t1\t" << estimate->sample_time_s
            << '\t' << (fit_valid ? 1 : 0)
            << '\t' << (fit_valid ? "QUADRATIC_FIT" : "KALMAN") << '\n';
}

/**
 * @brief 只读输出 estimator 内部 acceleration source，供 replay-only 架构诊断。
 *
 * selected acceleration 仍来自 production `estimate()`；KF/fitted 值只通过 const accessor
 * 暴露，不推进 estimator，也不改变后续 prediction/event ordering。
 */
void emit_acceleration_source(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "A\t" << index << "\t0\n";
    return;
  }
  const bool fit_valid = state.estimator->translation_fit_valid();
  const Eigen::Vector3d kf_acceleration =
    state.estimator->translation_filter_acceleration_ned_mps2_for_diagnostics();
  const Eigen::Vector3d fitted_acceleration =
    state.estimator->fitted_translation_acceleration_ned_mps2_for_diagnostics();
  if (!kf_acceleration.allFinite() || !fitted_acceleration.allFinite() ||
    !estimate->acceleration_ned_mps2.allFinite())
  {
    std::cout << "A\t" << index << "\t0\n";
    return;
  }

  std::cout << std::setprecision(17)
            << "A\t" << index << "\t1\t" << estimate->sample_time_s
            << '\t' << (fit_valid ? 1 : 0);
  for (const double value : {
      kf_acceleration.x(), kf_acceleration.y(), kf_acceleration.z(),
      fitted_acceleration.x(), fitted_acceleration.y(), fitted_acceleration.z(),
      estimate->acceleration_ned_mps2.x(), estimate->acceleration_ned_mps2.y(),
      estimate->acceleration_ned_mps2.z()})
  {
    std::cout << '\t' << value;
  }
  std::cout << '\n';
}

/**
 * @brief 只读输出 fitted velocity 及其 variance，供 VA0 offline observer 设计。
 *
 * 该 query 不调用 update/predict，不改变 estimator source selection 或 event ordering。
 */
void emit_kinematic_source(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "K\t" << index << "\t0\n";
    return;
  }
  const bool fit_valid = state.estimator->translation_fit_valid();
  const Eigen::Vector3d fitted_velocity =
    state.estimator->fitted_translation_velocity_ned_mps_for_diagnostics();
  const Eigen::Vector3d fitted_velocity_variance =
    state.estimator->fitted_translation_velocity_variance_ned_mps2_for_diagnostics();
  if (!fitted_velocity.allFinite() || !fitted_velocity_variance.allFinite() ||
    (fitted_velocity_variance.array() < 0.0).any())
  {
    std::cout << "K\t" << index << "\t0\n";
    return;
  }

  std::cout << std::setprecision(17)
            << "K\t" << index << "\t1\t" << estimate->sample_time_s
            << '\t' << (fit_valid ? 1 : 0);
  for (const double value : {
      fitted_velocity.x(), fitted_velocity.y(), fitted_velocity.z(),
      fitted_velocity_variance.x(), fitted_velocity_variance.y(),
      fitted_velocity_variance.z()})
  {
    std::cout << '\t' << value;
  }
  std::cout << '\n';
}

/**
 * @brief 只读输出 underlying CA-KF / fitted 两种 velocity source，供 source architecture 诊断。
 *
 * 只调用 const accessor；不会改变 production `estimate()` source selection 或 replay event order。
 */
void emit_velocity_source(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "V\t" << index << "\t0\n";
    return;
  }
  const bool fit_valid = state.estimator->translation_fit_valid();
  const Eigen::Vector3d kf_velocity =
    state.estimator->translation_filter_velocity_ned_mps_for_diagnostics();
  const Eigen::Vector3d kf_velocity_variance =
    state.estimator->translation_filter_velocity_variance_ned_mps2_for_diagnostics();
  const Eigen::Vector3d fitted_velocity =
    state.estimator->fitted_translation_velocity_ned_mps_for_diagnostics();
  if (!kf_velocity.allFinite() || !kf_velocity_variance.allFinite() ||
    !fitted_velocity.allFinite() || (kf_velocity_variance.array() < 0.0).any())
  {
    std::cout << "V\t" << index << "\t0\n";
    return;
  }

  std::cout << std::setprecision(17)
            << "V\t" << index << "\t1\t" << estimate->sample_time_s
            << '\t' << (fit_valid ? 1 : 0);
  for (const double value : {
      kf_velocity.x(), kf_velocity.y(), kf_velocity.z(),
      kf_velocity_variance.x(), kf_velocity_variance.y(), kf_velocity_variance.z(),
      fitted_velocity.x(), fitted_velocity.y(), fitted_velocity.z()})
  {
    std::cout << '\t' << value;
  }
  std::cout << '\n';
}

/**
 * @brief 输出下一次 measurement update 前的 translation filter state，仅供 replay 离线诊断。
 *
 * query 只读取当前 posterior position、underlying KF velocity/acceleration；scorer 将其与紧随其后的
 * formal INPUT 组合，按 production UAV-origin compensation 语义重建 position innovation。
 */
void emit_filter_state(std::size_t index, const ReplayState & state)
{
  const auto estimate = state.estimator->estimate();
  if (!estimate.has_value()) {
    std::cout << "S\t" << index << "\t0\n";
    return;
  }
  const Eigen::Vector3d kf_velocity =
    state.estimator->translation_filter_velocity_ned_mps_for_diagnostics();
  const Eigen::Vector3d kf_acceleration =
    state.estimator->translation_filter_acceleration_ned_mps2_for_diagnostics();
  if (!estimate->position_ned_m.allFinite() || !kf_velocity.allFinite() ||
    !kf_acceleration.allFinite())
  {
    std::cout << "S\t" << index << "\t0\n";
    return;
  }

  std::cout << std::setprecision(17)
            << "S\t" << index << "\t1\t" << estimate->sample_time_s;
  for (const double value : {
      estimate->position_ned_m.x(), estimate->position_ned_m.y(),
      estimate->position_ned_m.z(), kf_velocity.x(), kf_velocity.y(),
      kf_velocity.z(), kf_acceleration.x(), kf_acceleration.y(),
      kf_acceleration.z()})
  {
    std::cout << '\t' << value;
  }
  std::cout << '\n';
}

}  // namespace
}  // namespace aruco_precision_landing_cpp

int main()
{
  using namespace aruco_precision_landing_cpp;
  ReplayState state;
  bool configured = false;
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.empty() || line.front() == '#') {
      continue;
    }
    std::istringstream stream(line);
    std::string event;
    stream >> event;
    if (event == "CONFIG") {
      if (configured || !read_config(stream, state.config)) {
        std::cerr << "invalid CONFIG line\n";
        return 2;
      }
      try {
        state.history = std::make_unique<VehiclePoseHistory>(state.config.history);
        state.time_mapper = std::make_unique<Px4RosTimeMapper>(state.config.time_mapper);
        state.estimator = std::make_unique<DeckMotionEstimator>(state.config.estimator);
      } catch (const std::exception & exception) {
        std::cerr << "invalid replay configuration: " << exception.what() << '\n';
        return 2;
      }
      configured = true;
      continue;
    }
    if (!configured) {
      std::cerr << "CONFIG must precede replay events\n";
      return 2;
    }

    if (event == "TIMING_STATE") {
      Px4RosTimeMapperState mapper_state;
      int have_filtered_offset = 0;
      int have_last_observation = 0;
      if (!(stream >> mapper_state.filtered_offset_s >> mapper_state.last_receipt_time_s >>
        mapper_state.last_sync_timestamp_us >> have_filtered_offset >> have_last_observation))
      {
        std::cerr << "invalid TIMING_STATE line\n";
        return 2;
      }
      mapper_state.have_filtered_offset = have_filtered_offset != 0;
      mapper_state.have_last_observation = have_last_observation != 0;
      try {
        state.time_mapper->restore_state_for_replay(mapper_state);
      } catch (const std::exception & exception) {
        std::cerr << "invalid TIMING_STATE: " << exception.what() << '\n';
        return 2;
      }
      continue;
    }

    if (event == "ODOM") {
      double receipt_time_s = 0.0;
      std::uint64_t sample_timestamp_us = 0U;
      std::uint64_t sync_timestamp_us = 0U;
      double px = 0.0;
      double py = 0.0;
      double pz = 0.0;
      double qw = 1.0;
      double qx = 0.0;
      double qy = 0.0;
      double qz = 0.0;
      double vx = 0.0;
      double vy = 0.0;
      double vz = 0.0;
      int velocity_valid = 0;
      if (!(stream >> receipt_time_s >> sample_timestamp_us >> sync_timestamp_us >>
        px >> py >> pz >> qw >> qx >> qy >> qz >> vx >> vy >> vz >> velocity_valid))
      {
        std::cerr << "invalid ODOM line\n";
        return 2;
      }
      const Pose3d pose{
        Eigen::Vector3d{px, py, pz}, Eigen::Quaterniond{qw, qx, qy, qz}};
      // 与 production callback 一致：非法 NED pose/quaternion 在进入 clock sync 前就拒绝。
      if (!finite_quaternion(pose.rotation) || !pose.translation.allFinite()) {
        continue;
      }
      const auto mapping = state.time_mapper->update(
        sample_timestamp_us, sync_timestamp_us, receipt_time_s);
      if (mapping.has_value()) {
        if (mapping->history_reset_required) {
          state.history->reset();
        }
        VehicleKinematicState kinematic{
          pose, Eigen::Vector3d{vx, vy, vz}, velocity_valid != 0};
        state.history->add_sample(kinematic, mapping->sample_time_s);
      }
      continue;
    }

    if (event == "TIMING") {
      std::size_t index = 0U;
      double receipt_time_s = 0.0;
      std::uint64_t sample_timestamp_us = 0U;
      std::uint64_t sync_timestamp_us = 0U;
      if (!(stream >> index >> receipt_time_s >> sample_timestamp_us >> sync_timestamp_us)) {
        std::cerr << "invalid TIMING line\n";
        return 2;
      }
      const auto mapper_state_before = state.time_mapper->state();
      const auto mapping = state.time_mapper->update(
        sample_timestamp_us, sync_timestamp_us, receipt_time_s);
      if (!mapping.has_value()) {
        std::cout << "T\t" << index << "\t0\n";
      } else {
        std::cout << std::setprecision(17)
                  << "T\t" << index << "\t1\t" << mapping->sample_time_s
                  << "\t" << mapping->filtered_offset_s
                  << "\t" << (mapping->history_reset_required ? 1 : 0)
                  << "\t" << mapper_state_before.filtered_offset_s
                  << "\t" << mapper_state_before.last_receipt_time_s
                  << "\t" << mapper_state_before.last_sync_timestamp_us
                  << "\t" << (mapper_state_before.have_filtered_offset ? 1 : 0)
                  << "\t" << (mapper_state_before.have_last_observation ? 1 : 0) << '\n';
      }
      continue;
    }

    if (event == "INPUT") {
      double sample_time_s = 0.0;
      std::int32_t marker_id = -1;
      double px = 0.0;
      double py = 0.0;
      double pz = 0.0;
      double qw = 1.0;
      double qx = 0.0;
      double qy = 0.0;
      double qz = 0.0;
      double vx = 0.0;
      double vy = 0.0;
      double vz = 0.0;
      if (!(stream >> sample_time_s >> marker_id >>
        px >> py >> pz >> qw >> qx >> qy >> qz >> vx >> vy >> vz))
      {
        std::cerr << "invalid INPUT line\n";
        return 2;
      }
      const Pose3d relative_pose{
        Eigen::Vector3d{px, py, pz}, Eigen::Quaterniond{qw, qx, qy, qz}};
      const auto result = state.estimator->update(
        relative_pose, Eigen::Vector3d{vx, vy, vz}, marker_id, sample_time_s);
      std::cout << std::setprecision(17) << "U\t" << sample_time_s << "\t"
                << static_cast<int>(result.status) << '\n';
      continue;
    }

    if (event == "ARUCO") {
      double sample_time_s = 0.0;
      std::int32_t marker_id = -1;
      double px = 0.0;
      double py = 0.0;
      double pz = 0.0;
      double qw = 1.0;
      double qx = 0.0;
      double qy = 0.0;
      double qz = 0.0;
      if (!(stream >> sample_time_s >> marker_id >>
        px >> py >> pz >> qw >> qx >> qy >> qz))
      {
        std::cerr << "invalid ARUCO line\n";
        return 2;
      }
      const auto vehicle = state.history->lookup_state(sample_time_s);
      if (!vehicle.has_value() || !vehicle->velocity_valid) {
        std::cout << std::setprecision(17) << "U\t" << sample_time_s << "\tNO_HISTORY\n";
        continue;
      }
      const Pose3d camera_marker_pose{
        Eigen::Vector3d{px, py, pz}, Eigen::Quaterniond{qw, qx, qy, qz}};
      const auto transformed = transform_marker_to_uav_centered_ned(
        vehicle->pose.rotation, state.config.body_camera_pose, camera_marker_pose);
      if (!transformed.has_value()) {
        std::cout << std::setprecision(17) << "U\t" << sample_time_s << "\tTRANSFORM_FAILED\n";
        continue;
      }
      const auto result = state.estimator->update(
        *transformed, vehicle->velocity_ned_mps, marker_id, sample_time_s);
      std::cout << std::setprecision(17) << "U\t" << sample_time_s << "\t"
                << static_cast<int>(result.status) << '\n';
      continue;
    }

    if (event == "PREDICT") {
      std::size_t index = 0U;
      double publish_time_s = 0.0;
      if (!(stream >> index >> publish_time_s)) {
        std::cerr << "invalid PREDICT line\n";
        return 2;
      }
      emit_prediction(index, publish_time_s, state);
      continue;
    }

    if (event == "COVARIANCE") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid COVARIANCE line\n";
        return 2;
      }
      emit_covariance(index, state);
      continue;
    }

    if (event == "STATE_COVARIANCE") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid STATE_COVARIANCE line\n";
        return 2;
      }
      emit_state_covariance(index, state);
      continue;
    }

    if (event == "REGIME") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid REGIME line\n";
        return 2;
      }
      emit_regime(index, state);
      continue;
    }

    if (event == "ACCEL_SOURCE") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid ACCEL_SOURCE line\n";
        return 2;
      }
      emit_acceleration_source(index, state);
      continue;
    }

    if (event == "KINEMATIC_SOURCE") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid KINEMATIC_SOURCE line\n";
        return 2;
      }
      emit_kinematic_source(index, state);
      continue;
    }

    if (event == "VELOCITY_SOURCE") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid VELOCITY_SOURCE line\n";
        return 2;
      }
      emit_velocity_source(index, state);
      continue;
    }

    if (event == "FILTER_STATE") {
      std::size_t index = 0U;
      if (!(stream >> index)) {
        std::cerr << "invalid FILTER_STATE line\n";
        return 2;
      }
      emit_filter_state(index, state);
      continue;
    }

    std::cerr << "unknown replay event: " << event << '\n';
    return 2;
  }
  return configured ? 0 : 2;
}
