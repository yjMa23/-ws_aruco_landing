// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#ifndef ARUCO_PRECISION_LANDING_CPP__FIXED_LAG_INNOVATION_RECONSTRUCTION_HPP_
#define ARUCO_PRECISION_LANDING_CPP__FIXED_LAG_INNOVATION_RECONSTRUCTION_HPP_

#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Core>

#include "aruco_precision_landing_cpp/target_state_estimator.hpp"

namespace aruco_precision_landing_cpp
{

/**
 * @brief Fixed-lag innovation shadow 的统一 fail-closed 原因码。
 *
 * 数值与 replay telemetry 契约固定一致，不能按场景或实验结果重映射。
 */
enum class FixedLagInnovationFallbackReason : int
{
  kNone = 0,
  kDisabled = 1,
  kNoEstimatorEvent = 2,
  kHistoryResetOrGap = 3,
  kLatestEventStale = 4,
  kInsufficientHistoryCoverage = 5,
  kNonfiniteHistory = 6,
  kProductionInputInvalid = 7,
  kTerminalPhase = 8,
  kNonRelativeMpcMode = 9,
  kShadowSolveFailed = 10,
  kShadowResultNonfinite = 11,
  kShadowCommandContractViolation = 12
};

/**
 * @brief 一次因果 two-bin history 查询结果。
 *
 * 所有速度量均为 PX4 local NED 水平分量，单位 m/s。无效时严格 identity fallback：
 * reconstruction 为零且 shadow_relative_velocity 等于 production 输入。
 */
struct FixedLagInnovationQueryResult
{
  bool valid{false};
  FixedLagInnovationFallbackReason fallback_reason{
    FixedLagInnovationFallbackReason::kNoEstimatorEvent};
  bool latest_age_valid{false};
  double latest_age_s{0.0};
  Eigen::Vector2d recent_sum_xy{Eigen::Vector2d::Zero()};
  int recent_count{0};
  Eigen::Vector2d old_sum_xy{Eigen::Vector2d::Zero()};
  int old_count{0};
  Eigen::Vector2d reconstruction_xy{Eigen::Vector2d::Zero()};
  Eigen::Vector2d shadow_relative_velocity_xy{Eigen::Vector2d::Zero()};
};

/**
 * @brief 维护 TargetStateEstimator accepted velocity correction 的固定时滞因果历史。
 *
 * 类本身不依赖 ROS、Ground Truth 或 future prediction。`observe()` 必须在 production
 * `TargetStateEstimator::update()` 返回后调用，因此 event 的可见性由真实 callback 完成顺序保证；
 * `receipt_time_s` 只用于在线 age/bin 计算。模型固定为 0.40 s two-bin history 和冻结 OLS 系数。
 */
class FixedLagInnovationReconstruction
{
public:
  static constexpr double kHistoryWindowS = 0.40;
  static constexpr double kRecentBoundaryS = 0.20;
  static constexpr double kLatestEventMaxAgeS = 0.20;
  static constexpr double kRecentWeight = 1.0841008128249028;
  static constexpr double kOldWeight = -0.24123558180605872;
  static constexpr double kTimeToleranceS = 1.0e-9;

  /**
   * @brief 提交一次已经完成的 TargetStateEstimator update 结果。
   *
   * @param sequence replay provenance 的连续事件序号。
   * @param receipt_time_s ArUco callback receipt ROS time，单位 s。
   * @param sample_time_s 图像采样时间，单位 s，要求严格单调。
   * @param status production TargetStateEstimator update 状态。
   * @param posterior_velocity_xy update 返回的 posterior N/E 速度；estimate 无效时为 nullopt。
   *
   * 仅连续 `kUpdated` 且具备前一内部 posterior 时接受 `Delta v`。初始化、重初始化、reject、
   * sequence gap、sample-time 回退或非有限数据都会立即使当前连续 history segment 失效。
   */
  void observe(
    std::uint64_t sequence,
    double receipt_time_s,
    double sample_time_s,
    TargetStateUpdateStatus status,
    const std::optional<Eigen::Vector2d> & posterior_velocity_xy);

  /**
   * @brief 在控制周期查询 frozen two-bin reconstruction。
   *
   * @param query_time_s 当前 production control-cycle ROS time，单位 s。
   * @param production_relative_velocity_xy production Relative-MPC 当前 N/E 相对速度，单位 m/s。
   * @return 可用时返回冻结 reconstruction；不可用时严格返回 identity fallback 和唯一原因。
   */
  FixedLagInnovationQueryResult query(
    double query_time_s,
    const Eigen::Vector2d & production_relative_velocity_xy) const;

  /**
   * @brief 清空 innovation history、posterior provenance 和连续性状态。
   */
  void reset();

private:
  struct AcceptedEvent
  {
    double receipt_time_s{0.0};
    Eigen::Vector2d correction_xy{Eigen::Vector2d::Zero()};
  };

  void invalidate_segment();
  void prune_history(double newest_receipt_time_s);

  std::deque<AcceptedEvent> accepted_events_;
  std::optional<Eigen::Vector2d> previous_internal_velocity_xy_;
  std::optional<std::uint64_t> last_sequence_;
  std::optional<double> last_sample_time_s_;
  std::optional<double> last_receipt_time_s_;
  std::optional<double> continuous_segment_start_time_s_;
  bool have_observed_event_{false};
  bool latest_event_continuous_update_{false};
};

}  // namespace aruco_precision_landing_cpp

#endif  // ARUCO_PRECISION_LANDING_CPP__FIXED_LAG_INNOVATION_RECONSTRUCTION_HPP_
