// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <optional>
#include "aruco_precision_landing_cpp/terminal_nominal_model.hpp"

namespace aruco_precision_landing_cpp
{
/**
 * @brief 为test-only proposed接近投影原native请求，保留原控制球/旧控制球和正余量。
 * @param previous 实际旧控制，N和FRD rad/s；requested为未修改的native输出。
 * @return 原绝对/增量交集内的控制；非法/空交集无输出，无采用或plant副作用。
 * @note 固定.05s资格域；不能单独证明连续路径、终端或真实执行安全，无预期异常。
 */
inline std::optional<TerminalNominalControl> observed_approach_control(
  const TerminalNominalControl & previous, const TerminalNominalControl & requested)
{
  const auto old = TerminalNominalModel::pack_control(previous);
  auto u = TerminalNominalModel::pack_control(requested);
  const Eigen::Vector4d lower(0., -1.5, -1.5, -1.5), upper(30., 1.5, 1.5, 1.5);
  const Eigen::Vector4d delta(3., .15, .15, .15), radius(.001, .0001, .0001, .0001);
  const Eigen::Vector4d reserve = 1e-6 * Eigen::Vector4d(30., 1.5, 1.5, 1.5);
  if (!old.allFinite() || !u.allFinite() || u[0] <= 0. ||
    (old.array() < lower.array()).any() || (old.array() > upper.array()).any())
  {
    return std::nullopt;
  }
  for (int j = 0; j < 4; ++j) {
    const double a = std::max(lower[j] + radius[j] + reserve[j],
      old[j] - delta[j] + 2. * radius[j] + reserve[j]);
    const double b = std::min(upper[j] - radius[j] - reserve[j],
      old[j] + delta[j] - 2. * radius[j] - reserve[j]);
    if (a > b) {return std::nullopt;}
    u[j] = std::clamp(u[j], a, b);
  }
  return TerminalNominalControl{u[0], u.tail<3>()};
}
}  // namespace aruco_precision_landing_cpp
