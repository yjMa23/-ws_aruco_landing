// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "observed_common_source.hpp"
#include "../contact_baseline_vertical_offline/frozen_baseline_vertical_task.hpp"
#include "aruco_precision_landing_cpp/contact_window_task.hpp"

namespace aruco_precision_landing_cpp::observed_common
{
/**
 * @brief 只用同origin原观测估计与实际UAV/旧cache构造原baseline反馈，不调用deck GT。
 * @param frame 封存source；state为独立执行器真实UAV nominal状态，control为实际旧cache。
 * @param parameters 原同一physical模型，用于COM→B与UAV自身加速度。
 * @param visual_short/long_timeout 原YAML视失阈值(.5/2s)，不改变原门。
 * @return invalid source清estimated_state/prediction；current mean的state age0而visual age保留。
 * @throws runtime_error COM→B转换失败，不发布/推进plant，不修改frozen profile/history。
 */
FrozenVerticalInput feedback(const Frame & frame, const TerminalNominalState & state,
  const TerminalNominalControl & control, const TerminalNominalParameters & parameters,
  double visual_short_timeout_s, double visual_long_timeout_s);

/** @brief 仅由已校验source构造新统计purpose终端forecast；invalid/H0不造有效mean。 */
ContactWindowInput forecast(const Frame & frame, const Source & source,
  const TerminalNominalState & state, const TerminalNominalControl & previous,
  const TerminalNominalParameters & parameters, std::uint64_t generation);
}  // namespace aruco_precision_landing_cpp::observed_common
