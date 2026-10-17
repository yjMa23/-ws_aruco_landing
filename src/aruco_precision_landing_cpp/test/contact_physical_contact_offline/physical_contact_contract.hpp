// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <optional>

namespace aruco_precision_landing_cpp::physical_contact
{
constexpr double continuation_s=1.;
constexpr double position_ack_s=.020;
constexpr double dwell_s=.100;
constexpr double approach_s=continuation_s-position_ack_s-dwell_s;
constexpr double frequency_radps=8./approach_s;
/**
 * @brief 独立物理首触窗的采样必要条件；不影响原捕获门，不提供连续驻留正资格。
 * @param capture 原固定捕获时刻Tc（秒），first为实际首触，settled为原采样确认时刻，end为实际结束。
 * @return 时刻有效、结束固定、首触在[Tc+20ms,Tc+900ms]且采样确认在首触+100ms与固定结束之间时true。
 * @note 只作离线后评价；无控制输出/状态修改，不可视为着陆成功或连续quiet证明。
 */
inline bool sampled_window_accepted(
  const std::optional<double> & capture,double first,double settled,double end)
{
  if(!capture||!std::isfinite(*capture)||*capture<0.||!std::isfinite(first)||
    !std::isfinite(settled)||!std::isfinite(end)){return false;}
  return end==*capture+continuation_s&&first>=*capture+position_ack_s&&
         first<=*capture+continuation_s-dwell_s&&settled>=first+dwell_s&&settled<=end;
}
}  // namespace aruco_precision_landing_cpp::physical_contact
