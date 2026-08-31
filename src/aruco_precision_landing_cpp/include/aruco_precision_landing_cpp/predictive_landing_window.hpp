// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#ifndef ARUCO_PRECISION_LANDING_CPP__PREDICTIVE_LANDING_WINDOW_HPP_
#define ARUCO_PRECISION_LANDING_CPP__PREDICTIVE_LANDING_WINDOW_HPP_

#include "aruco_precision_landing_cpp/deck_motion_estimator.hpp"

#include <cstdint>
#include <vector>

namespace aruco_precision_landing_cpp
{

/**
 * @brief Predictive Landing Window 拒绝原因位掩码。
 */
enum class PredictiveLandingWindowRejectReason : std::uint32_t
{
  kNone = 0U,
  kCurrentReadinessInvalid = 1U << 0U,
  kPredictionMissing = 1U << 1U,
  kPredictionStale = 1U << 2U,
  kNoTrustedFutureQuantity = 1U << 3U,
  kTrajectoryCoverageInsufficient = 1U << 4U,
  kInvalidPredictionPoint = 1U << 5U,
  kInvalidTimeOrdering = 1U << 6U,
  kFutureTiltUnsafe = 1U << 7U,
  kFutureVerticalMotionUnsafe = 1U << 8U,
  kAngularMotionAlarm = 1U << 9U,
  kFutureAngularMotionUnsafe = 1U << 10U,
  kReserved = 1U << 11U,
};

constexpr std::uint32_t predictive_landing_window_reason_mask(
  PredictiveLandingWindowRejectReason reason)
{
  return static_cast<std::uint32_t>(reason);
}

/**
 * @brief Predictive Landing Window 的冻结配置。
 *
 * trusted horizon 均相对 production prediction publish time。只有 enable=true 的 quantity
 * 参与未来安全 veto；每个 quantity 只在自己的 trusted horizon 内被使用。
 */
struct PredictiveLandingWindowParameters
{
  double max_prediction_age_s{0.20};

  bool future_tilt_enabled{false};
  double future_tilt_trusted_horizon_s{0.0};
  double future_max_tilt_rad{0.08726646259971647};
  double future_tilt_guard_margin_start_rad{0.0};
  double future_tilt_guard_margin_end_rad{0.0};

  bool future_vertical_velocity_enabled{false};
  double future_vertical_velocity_trusted_horizon_s{0.0};
  double future_max_abs_vertical_velocity_mps{0.60};

  bool future_angular_velocity_enabled{false};
  double future_angular_velocity_trusted_horizon_s{0.0};
  double future_max_angular_speed_radps{0.7853981633974483};
};

/**
 * @brief 单次 Predictive Landing Window 输入。
 *
 * reactive_window_open 由现有 Reactive LandingWindow 的完整迟滞结果产生，不使用 Ground Truth。
 * prediction_points 必须来自 production DeckMotionEstimator::predict()。
 */
struct PredictiveLandingWindowInput
{
  bool reactive_window_open{false};
  bool prediction_valid{false};
  double prediction_age_s{0.0};
  bool angular_motion_tail_alarm{false};
  std::vector<DeckMotionPredictionPoint> prediction_points;
};

/**
 * @brief Predictive Landing Window 单次输出。
 */
struct PredictiveLandingWindowResult
{
  bool window_open{false};
  bool future_conditions_satisfied{false};
  double safe_duration_s{0.0};
  double evaluated_horizon_s{0.0};
  double earliest_unsafe_time_s{0.0};
  bool earliest_unsafe_time_valid{false};
  double max_future_tilt_rad{0.0};
  double max_abs_future_vertical_velocity_mps{0.0};
  double max_future_angular_speed_radps{0.0};
  std::uint32_t reject_reasons{predictive_landing_window_reason_mask(
      PredictiveLandingWindowRejectReason::kNone)};
};

/**
 * @brief 扫描 production future trajectory 中的连续安全区间。
 *
 * 本类不依赖 ROS、PX4 或 Ground Truth，也不保存跨周期迟滞状态。Reactive LandingWindow
 * 已经负责当前条件的 1 s 连续满足；本类只回答“各 quantity 的 trusted lookahead 内是否存在
 * future safety violation”，因此只能 veto，不能比 Reactive Window 更早打开。
 */
class PredictiveLandingWindow
{
public:
  /**
   * @brief 创建 Predictive Landing Window 并校验配置。
   *
   * @throws std::invalid_argument 任一阈值/时域非有限、为负，或启用 quantity 的安全阈值非法。
   */
  explicit PredictiveLandingWindow(const PredictiveLandingWindowParameters & parameters);

  /**
   * @brief 对当前 prediction trajectory 执行一次 fail-closed future-window 扫描。
   *
   * @param input Reactive Window 状态、prediction age、tail alarm 与 future points。
   * @return 联合安全 lookahead、最早 future unsafe time、最大 future motion 指标和拒绝原因。
   */
  PredictiveLandingWindowResult evaluate(const PredictiveLandingWindowInput & input) const;

  /**
   * @brief 清除状态。
   *
   * 第一版 evaluator 本身无跨周期状态；保留该接口用于与其它窗口类一致的 deterministic reset。
   */
  void reset();

private:
  PredictiveLandingWindowParameters parameters_;
};

}  // namespace aruco_precision_landing_cpp

#endif  // ARUCO_PRECISION_LANDING_CPP__PREDICTIVE_LANDING_WINDOW_HPP_
