// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#ifndef ARUCO_PRECISION_LANDING_CPP__PX4_ROS_TIME_MAPPER_HPP_
#define ARUCO_PRECISION_LANDING_CPP__PX4_ROS_TIME_MAPPER_HPP_

#include <cstdint>
#include <optional>

namespace aruco_precision_landing_cpp
{

/**
 * @brief PX4 微秒时间戳到 ROS 时间域的低通映射参数。
 */
struct Px4RosTimeMapperParameters
{
  double clock_offset_filter_gain{0.05};
  double max_clock_offset_jump_s{0.10};
};

/**
 * @brief 一帧 PX4 时间戳映射后的确定性 timing provenance。
 */
struct Px4RosTimeMapping
{
  double sample_time_s{0.0};
  double filtered_offset_s{0.0};
  bool history_reset_required{false};
};

/**
 * @brief `Px4RosTimeMapper` 的完整有状态滤波快照，仅用于确定性 offline replay。
 *
 * 该快照不进入控制或估计器计算；production 只读取它用于 shadow provenance，offline
 * replay 才允许恢复它，以便 Bag 从 mapper 已经运行后的时刻开始记录时仍能精确重放。
 */
struct Px4RosTimeMapperState
{
  double filtered_offset_s{0.0};
  double last_receipt_time_s{0.0};
  std::uint64_t last_sync_timestamp_us{0U};
  bool have_filtered_offset{false};
  bool have_last_observation{false};
};

/**
 * @brief 用 callback ROS receipt time 将 PX4 sample timestamp 映射到 ROS 时间域。
 *
 * 每个有效 sync timestamp 产生 `receipt - sync` offset observation，并按固定增益低通。
 * ROS/PX4 时间回退或 offset 大幅跳变时重新初始化映射，并通过返回值要求调用者清空
 * 旧 `VehiclePoseHistory`。类不依赖 ROS 消息，便于 production 与 offline replay 共享
 * 完全相同的时间数学。
 */
class Px4RosTimeMapper
{
public:
  /**
   * @brief 创建 mapper 并校验增益和最大允许 offset 跳变。
   * @throws std::invalid_argument 参数非法时抛出。
   */
  explicit Px4RosTimeMapper(const Px4RosTimeMapperParameters & parameters);

  /**
   * @brief 消费一帧 PX4 timestamp 与 callback receipt time。
   *
   * @param sample_timestamp_us PX4 实际采样时间，单位 us，必须非零。
   * @param sync_timestamp_us 用于时钟 offset 观测的 PX4 时间，单位 us，必须非零。
   * @param receipt_time_s callback 内 `get_clock()->now()`，ROS 时间秒。
   * @return 成功时返回 mapped sample time、filtered offset 和 history reset 标志；重复 sync、
   *         零 timestamp、非有限或非正 receipt time 时返回 `std::nullopt` 且状态不产生
   *         可用 mapping。
   */
  std::optional<Px4RosTimeMapping> update(
    std::uint64_t sample_timestamp_us,
    std::uint64_t sync_timestamp_us,
    double receipt_time_s);

  /**
   * @brief 清除全部时间映射状态。
   */
  void reset();

  /**
   * @brief 返回当前 mapper 状态快照，不修改任何 production 行为。
   */
  Px4RosTimeMapperState state() const;

  /**
   * @brief 仅供 deterministic offline replay 恢复录制前的 mapper 状态。
   * @param state 由 production shadow provenance 记录的完整 pre-update 状态。
   * @throws std::invalid_argument 快照内部不一致或包含非法数值时抛出。
   */
  void restore_state_for_replay(const Px4RosTimeMapperState & state);

private:
  Px4RosTimeMapperParameters parameters_;
  double filtered_offset_s_{0.0};
  double last_receipt_time_s_{0.0};
  std::uint64_t last_sync_timestamp_us_{0U};
  bool have_filtered_offset_{false};
  bool have_last_observation_{false};
};

}  // namespace aruco_precision_landing_cpp

#endif  // ARUCO_PRECISION_LANDING_CPP__PX4_ROS_TIME_MAPPER_HPP_
