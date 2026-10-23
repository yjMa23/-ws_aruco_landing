// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
namespace aruco_precision_landing_cpp::native_forest_offline
{
/** @brief 原失败问题的一次等价表示重试；raw与原坐标认证结果分别保存。 */
struct Retry
{
  native_support_offline::Result raw,mapped;
  std::vector<double> row_scales;double objective_scale{1.},whole_s{0.};
};
/**
 * @brief 可逆二次幂行/目标缩放后使用同一固定后端，并在原坐标重新认证。
 * @param p 原unitbox问题，q为原support方向；phase时q为空。
 * @param phase phase的缩放slack不是原slack，仅mapped.certified_bound为原delta下界。
 * @return 缩放原始结果、正缩放系数和映回非负候选证书；无效值不提供资格。
 * @throws 非法输入/数值/分配异常沿用原后端；无GT/状态/约束变化。
 */
Retry retry_equilibrated(const native_support_offline::Problem & p,
  const std::vector<double> & q,bool phase);
}
