// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_physical_interpolation_offline/physical.hpp"
#include "../contact_positive_dual_offline/purify.hpp"
namespace aruco_precision_landing_cpp::purified_transaction_offline
{
/**
 * @brief 就地把本次原生返回变为非负稀疏Oracle；默认raw/numeric/原严格点状态不变。
 * @param model 当前不可变原P/版本；q为同次目标；upper为已实际支付原Backend的返回。
 * @param deadline 全事务共同CPU期限；所有认证/失败回退/转换及元数据开销属于主core。
 * @return 本次attempted/selected及完整证书/成本；失败保留原Oracle，不复用档案或重试。
 * @note Frame仍须独立认证实际返回权重；该回调不生成源/控制资格或调用额外LP。
 */
physical_interpolation_offline::Json transform(const row_cone_offline::Model & model,
  const std::vector<double> & q,demand_witness_offline::Upper & upper,row_cone_offline::Clock::time_point deadline);
}
