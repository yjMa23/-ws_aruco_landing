// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <limits>
#include <vector>

namespace aruco_precision_landing_cpp::native_support_offline
{
/** @brief row-major有限半空间A u≤b，u∈[-1,1]^n；不含真实观测/执行资格。 */
struct Problem {int columns{0}; std::vector<double> a, b;};
/** @brief 原始后端结果及向外证书；valid不代表集合非空/可达或控制授权。 */
struct Result
{
  bool valid{false};
  int status{-1}, iterations{0};
  std::vector<double> primal, dual;
  double certified_bound{std::numeric_limits<double>::quiet_NaN()};
  double prepare_s{0.0}, solve_s{0.0}, certify_s{0.0}, total_s{0.0};
};
/**
 * @brief 用任意有限非负行乘子计算unitbox残差补偿证书，不使用primal。
 * @param problem 原存储binary64 A/b，1..7列及0..2048行。
 * @param dual 行乘子；负值先置零，非有限拒绝。
 * @param objective support方向n维；phase为空，归一化行乘子给minδ下界。
 * @param phase true为Au−δ≤b的相位下界，false为qᵀu上界。
 * @return 向外支持上界或phase下界；分母不能认证正/溢出抛runtime_error。
 * @throws std::invalid_argument 维度/资源/非有限输入非法，无状态或控制副作用。
 */
double certify(const Problem & problem, const std::vector<double> & dual,
  const std::vector<double> & objective, bool phase);
/**
 * @brief 既有HPIPM固定ROBUST配置求零Hessian LP，再调用独立于primal的向外认证。
 * @param problem 同certify；phase要求至少一行且δ无box，不添加人工下侧约束。
 * @param objective support方向或phase空方向；不读取GT/未来观测。
 * @param phase false为support，true为phase；原始返回值保留，不回退其它配置。
 * @return 仅status0且数值/证书有效时valid，失败不提供可消费bound；保留primal/dual。
 * @throws std::invalid_argument 输入非法；分配失败沿标准异常，无控制副作用。
 */
Result solve(const Problem & problem, const std::vector<double> & objective, bool phase);
}
