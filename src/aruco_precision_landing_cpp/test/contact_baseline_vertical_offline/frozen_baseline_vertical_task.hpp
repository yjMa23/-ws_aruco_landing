// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "frozen_baseline_bridge.hpp"
#include "aruco_precision_landing_cpp/landing_window.hpp"
#include "aruco_precision_landing_cpp/relative_descent_controller.hpp"
#include "aruco_precision_landing_cpp/final_descent_controller.hpp"
#include "aruco_precision_landing_cpp/motion_predictor.hpp"

namespace aruco_precision_landing_cpp
{
/** @brief 仅视觉接管后的原接触前状态；ContactHandoff不实施接触后保持。 */
enum class FrozenVerticalState {Track, Wait, Descend, TestHeight, Final, Candidate, Recover, ContactHandoff, Abort};

/** @brief 同时刻body原点及已对齐观测；PX4 flags独立输入，不能由评价gap生成。 */
struct FrozenVerticalInput
{
  FrozenBaselineInput horizontal;
  NativeExecutionState body;
  double now_s{0.0};
  double estimator_state_age_s{0.0};
  double deck_roll_rad{0.0};
  double deck_pitch_rad{0.0};
  double attitude_age_s{0.0};
  std::optional<double> deck_vertical_velocity_ned_mps;
  TouchdownDetectorInput land_status;
  bool short_visual_loss{false};
  bool manual_abort{false};
};

/** @brief 原任务诊断与可选独立POSITION输出；无指令时调用方不得自行推进plant。 */
struct FrozenVerticalOutput
{
  std::optional<trajectory_setpoint_s> setpoint;
  std::optional<FrozenBaselineOutput> horizontal;
  FrozenVerticalState before{FrozenVerticalState::Track}, after{FrozenVerticalState::Track};
  LandingWindowResult window;
  TouchdownDetectorOutput touchdown;
  TouchdownDetectorOutput detector_after_control;
  std::optional<RelativeDescentOutput> descent;
  std::optional<FinalDescentOutput> final;
  bool held_latest_position{false};
  bool reentry_locked{false};
  double height_reference_m{0.0};
};

/**
 * @brief 复用冻结primitive的ROS-free视觉后任务接线，不发布、不消费owner或推进plant。
 * @details 默认采用YAML禁用下降；显式true仅允许known-synthetic fixture。body非法、
 * 时钟不单调/不与dt匹配或人工中止锁存Abort；无tracker复用原POSITION hold-last并清FF。
 * 接触确认仅交出handoff请求，不能宣称原节点接触后状态已复现。
 */
class FrozenBaselineVerticalTask
{
public:
  /** @brief 按原source profile构造；原类非法参数/QP初始化异常直接传播。 */
  explicit FrozenBaselineVerticalTask(TrackingControlMode mode,
    bool synthetic_descent = false, bool synthetic_final = false);
  /** @brief 输入NED m/mps/rad、同域秒和dt∈(0,.05]；返回全部诊断，无外部控制副作用。 */
  FrozenVerticalOutput update(const FrozenVerticalInput & input);
private:
  FrozenBaselineBridge horizontal_;
  MotionPredictor predictor_;
  LandingWindow window_;
  RelativeDescentController descent_;
  FinalDescentController final_;
  TouchdownDetector detector_;
  TouchdownDetectorOutput previous_touchdown_;
  bool descent_enabled_, final_enabled_, locked_{false}, have_time_{false}, have_target_{false};
  double previous_time_{0.0}, height_reference_{0.0};
  FrozenVerticalState state_{FrozenVerticalState::Track};
  Eigen::Vector3d target_position_{Eigen::Vector3d::Zero()};
};
}  // namespace aruco_precision_landing_cpp
