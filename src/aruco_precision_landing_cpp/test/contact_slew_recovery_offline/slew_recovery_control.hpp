// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_SLEW_RECOVERY_OFFLINE__SLEW_RECOVERY_CONTROL_HPP_
#define CONTACT_SLEW_RECOVERY_OFFLINE__SLEW_RECOVERY_CONTROL_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include "aruco_precision_landing_cpp/terminal_nominal_model.hpp"

namespace aruco_precision_landing_cpp
{
/**
 * @brief 将原native请求投影到独立恢复控制的绝对界与实际旧控制增量界交集。
 * @param actual_previous 最近实际采用的物理推力N与FRD角速度rad/s，必须在原绝对界内。
 * @param native_requested 当前原native请求；有限且推力正，原请求不会被修改或重分类。
 * @param next_hold_s 下一实际ZOH保持时长，(0,.05]s；按原50ms增量比例限制。
 * @param recovery_feedback_confirmed 独立owner已确认POSITION恢复反馈，未确认不得产生控制。
 * @return 独立RECOVERY_GOVERNOR控制；非法入口返回nullopt，无异常或采用/plant副作用。
 * @note 仅保证原控制绝对/增量门；调用者仍须验证全部实际path39及几何/恢复预算。
 */
inline std::optional<TerminalNominalControl> slew_recovery_control(
  const TerminalNominalControl & actual_previous,
  const TerminalNominalControl & native_requested,
  double next_hold_s, bool recovery_feedback_confirmed)
{
  if (!recovery_feedback_confirmed || !std::isfinite(next_hold_s) ||
    next_hold_s <= 0.0 || next_hold_s > .05)
  {
    return std::nullopt;
  }
  const auto a = TerminalNominalModel::pack_control(actual_previous);
  auto u = TerminalNominalModel::pack_control(native_requested);
  const Eigen::Vector4d lower(0.,-1.5,-1.5,-1.5), upper(30.,1.5,1.5,1.5);
  const Eigen::Vector4d delta = Eigen::Vector4d(3.,.15,.15,.15) * (next_hold_s/.05);
  if (!a.allFinite() || !u.allFinite() || u[0] <= 0. || delta.minCoeff() <= 0. ||
    (a.array() < lower.array()).any() || (a.array() > upper.array()).any())
  {
    return std::nullopt;
  }
  // 约束actual命令而非更改native内核；缩短保持段不消耗完整50ms的增量预算。
  for (int i = 0; i < 4; ++i) {
    u[i] = std::clamp(u[i],std::max(lower[i],a[i]-delta[i]),std::min(upper[i],a[i]+delta[i]));
  }
  return TerminalNominalControl{u[0],u.tail<3>()};
}
}  // namespace aruco_precision_landing_cpp
#endif
