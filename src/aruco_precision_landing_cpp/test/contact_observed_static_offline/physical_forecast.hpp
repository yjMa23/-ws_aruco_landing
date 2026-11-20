// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_incremental_halfspace_offline/fixed_leaf.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <functional>
#include <vector>

namespace aruco_precision_landing_cpp::observed_static_offline
{
using PhysicalHistories=std::array<std::vector<incremental_halfspace_offline::Measurement>,6>;
/** @brief 未注册的strip二次参考、完整200cell及严格点界；不授予Source或控制资格。 */
struct PhysicalForecast
{
  nlohmann::json strip_mean_pva,publication,point_bounds,summary;
};
/**
 * @brief 以同帧完整P及本代因果观测构造物理覆盖、同一C2和连续strip误差外包。
 * @param input 原六轴当前P/spec/key/revision及物理J；origin为共同绝对秒。
 * @param histories 六轴本代全部有限有序Measurement，末样本必须等于origin；单位m/rad及秒。
 * @param emit 接收begin及每个完整bin的实际稀疏上界证据；回调异常原样上抛。
 * @param admit 原资源/单调时钟接纳回调，每bin/查询/普通记录前调用；不得重置预算。
 * @return 仅strip结果，保留原L1姿态球；world补回、实际qhat认证及end封口由调用者完成。
 * @throws std::exception 身份/维度/有限性/行上限/FP环境/空交或回调失败时拒绝，不返回部分出版。
 * @note 仅复用原Support作提案；所有落盘upper由实际非负证书与unitbox残差重新认证。
 * 不读取Sensor/GT/控制阶段，不修改原P、历史、数值容差或物理验收门。
 */
PhysicalForecast build_physical_forecast(const nlohmann::json & input,const PhysicalHistories & histories,
  const std::function<void(nlohmann::json)> & emit,const std::function<void()> & admit);
}
