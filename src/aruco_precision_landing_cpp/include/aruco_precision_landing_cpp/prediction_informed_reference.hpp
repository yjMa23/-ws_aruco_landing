// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#ifndef ARUCO_PRECISION_LANDING_CPP__PREDICTION_INFORMED_REFERENCE_HPP_
#define ARUCO_PRECISION_LANDING_CPP__PREDICTION_INFORMED_REFERENCE_HPP_

#include "aruco_precision_landing_cpp/deck_motion_estimator.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

#include <Eigen/Core>

namespace aruco_precision_landing_cpp
{

/**
 * @brief Prediction-informed 水平参考的拒绝原因位掩码。
 */
enum class PredictionInformedReferenceRejectReason : std::uint32_t
{
  kNone = 0U,
  kInvalidUavPosition = 1U << 0U,
  kPredictionMissing = 1U << 1U,
  kPredictionStale = 1U << 2U,
  kTrajectoryInvalid = 1U << 3U,
  kTrajectoryCoverageInsufficient = 1U << 4U,
  kRequestedSampleUnavailable = 1U << 5U,
  kReferenceNonfinite = 1U << 6U,
};

constexpr std::uint32_t prediction_informed_reference_reason_mask(
  PredictionInformedReferenceRejectReason reason)
{
  return static_cast<std::uint32_t>(reason);
}

/**
 * @brief Prediction-informed 水平参考参数。
 *
 * lookahead 和 trusted horizon 都相对 production prediction publish time。第一版只使用
 * future horizontal position，不使用尚未建立 trusted horizon 的 future horizontal velocity。
 */
struct PredictionInformedReferenceParameters
{
  double lookahead_s{0.45};
  double horizontal_position_trusted_horizon_s{0.55};
  double max_prediction_age_s{0.20};
};

/**
 * @brief 单周期 Prediction-informed Reference 输入。
 */
struct PredictionInformedReferenceInput
{
  Eigen::Vector2d uav_position_xy_ned{Eigen::Vector2d::Zero()};
  std::optional<DeckMotionPrediction> prediction;
};

/**
 * @brief 单周期 Prediction-informed Reference 结果。
 */
struct PredictionInformedReferenceResult
{
  bool valid{false};
  Eigen::Vector2d reference_xy_ned{Eigen::Vector2d::Zero()};
  Eigen::Vector2d relative_future_deck_xy_ned{Eigen::Vector2d::Zero()};
  double selected_relative_time_s{0.0};
  double prediction_age_s{0.0};
  std::size_t selected_point_index{0U};
  std::uint32_t reject_reasons{prediction_informed_reference_reason_mask(
      PredictionInformedReferenceRejectReason::kNone)};
};

/**
 * @brief 将 6-DoF DeckMotionPrediction 的可信 future horizontal position 转换为 local-NED 参考。
 *
 * prediction trajectory 使用每次发布时冻结的 `uav_origin_ned`。因此 absolute future deck
 * reference 等于当前 PX4 local-NED UAV position 加上选中 prediction point 的 relative position。
 * 本类不依赖 ROS、PX4 消息或 Ground Truth；任何 freshness、trajectory 或数值异常都 fail closed。
 */
class PredictionInformedReference
{
public:
  /**
   * @brief 创建 Reference Adapter 并校验 lookahead/trusted horizon/freshness 参数。
   *
   * @throws std::invalid_argument 参数非有限、非法，或 lookahead 超过 trusted horizon。
   */
  explicit PredictionInformedReference(
    const PredictionInformedReferenceParameters & parameters);

  /**
   * @brief 生成一次 shadow horizontal landing reference。
   *
   * @param input 当前 UAV local-NED XY 与 production DeckMotionPrediction。
   * @return 有效 reference 或 fail-closed reject reasons。
   */
  PredictionInformedReferenceResult evaluate(
    const PredictionInformedReferenceInput & input) const;

private:
  PredictionInformedReferenceParameters parameters_;
};

}  // namespace aruco_precision_landing_cpp

#endif  // ARUCO_PRECISION_LANDING_CPP__PREDICTION_INFORMED_REFERENCE_HPP_
