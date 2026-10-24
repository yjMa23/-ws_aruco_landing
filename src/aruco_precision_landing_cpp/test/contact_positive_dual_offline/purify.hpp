// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_row_cone_offline/kernel.hpp"
#include <string>
namespace aruco_precision_landing_cpp::positive_dual_offline
{
using Problem=native_support_offline::Problem;
using I=joint_strip_offline::Interval;
using Clock=row_cone_offline::Clock;
/** @brief 原已付dual的稀疏非负证书或显式失败；不含源/控制资格。 */
struct Result
{
  bool valid{false},tight{false};std::string reason;
  std::vector<int> rows;std::vector<double> weights;std::vector<I> residual;
  double upper{},erased_weight_max{},total_s{};int steps{},pivots{},zero_steps{};
};
/**
 * @brief 原非负dual单次非基扫描/成本下降消元，最终原行及单位盒残差重新认证。
 * @param p 不变完整原P；q为同次原目标；dual为实际已付有限非负原生行乘子。
 * @param native_bound 原同P/q已认证native界，单位同目标；deadline为单调绝对CPU期限。
 * @return 至多n项原行非负证书；tight须U≤原界+1e−10，失败保留原因/步数/实际耗时。
 * @note 逆/步长只作数值提案；离开行置零误差由最终残差全补偿，任何负权重直接失败。
 * @throws 无；非法/非有限/舍入/秩/超时/算术异常转valid=false，无原生求解/GT/控制副作用。
 */
Result purify(const Problem & p,const std::vector<double> & q,const std::vector<double> & dual,
  double native_bound,Clock::time_point deadline);
}
