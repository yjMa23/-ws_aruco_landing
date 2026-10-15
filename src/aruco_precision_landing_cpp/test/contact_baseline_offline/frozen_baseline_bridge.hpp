// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "native_position_rate_adapter.hpp"
#include "aruco_precision_landing_cpp/moving_target_tracking_controller.hpp"
#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"
#include "aruco_precision_landing_cpp/prediction_informed_reference.hpp"

namespace aruco_precision_landing_cpp
{
/** @brief 原node有效水平分支的同步离线输入；vertical/yaw由原任务层提供，不在本类决定下降。 */
struct FrozenBaselineInput
{
  MovingTargetTrackingInput tracking;
  std::optional<DeckMotionPrediction> prediction;
  bool terminal_phase{false};
  double vertical_target_z_ned_m{0.0};
  std::optional<double> vertical_velocity_ned_mps;
  double yaw_rad{0.0};
};

/** @brief 分离原MPC诊断、选中tracker和实际DTO；failed MPC与当次有效rule fallback不混同。 */
struct FrozenBaselineOutput
{
  trajectory_setpoint_s setpoint;
  MovingTargetTrackingCommand horizontal;
  RelativeMpcResult mpc;
  bool selected_rule_fallback{false};
  bool terminal_disengaged{false};
};

/**
 * @brief 只读冻结原类，复现原node有效水平接线并生成原PX4掩码；不发布或推进plant。
 *
 * 使用源码YAML配置与历史PIRMPC vff=.25；并行tracker、current QP输入、终端停用/失败
 * reset和当次rule fallback保持。无效tracking返回nullopt并清history；原hold-last及任务状态机
 * 不在本接口冒充复现。要求调用方给出同采样时刻body-origin定位量。
 */
class FrozenBaselineBridge
{
public:
  /** @brief 构造三个冻结模式之一；未知模式invalid_argument，原QP初始化失败runtime_error。 */
  explicit FrozenBaselineBridge(TrackingControlMode mode);

  /**
   * @brief 执行原有效水平分支，位置m/速度mps/加速度mps2/yaw rad，dt∈(0,.05]。
   * @return 有效DTO与独立MPC诊断；原tracker或native输入域无效时nullopt并清history。
   * @note 不执行native控制、owner/clock/恢复任务或plant；无外部控制副作用。
   */
  std::optional<FrozenBaselineOutput> update(const FrozenBaselineInput & input);

  /** @brief 清primary、parallel fallback与QP warm/previous-u历史，保持原初始化workspace。 */
  void reset();

private:
  TrackingControlMode mode_;
  MovingTargetTrackingController tracking_;
  MovingTargetTrackingController fallback_;
  PredictionInformedReference reference_;
  std::unique_ptr<RelativeMpcController> mpc_;
  Eigen::Vector2d previous_control_{Eigen::Vector2d::Zero()};
};
}  // namespace aruco_precision_landing_cpp
