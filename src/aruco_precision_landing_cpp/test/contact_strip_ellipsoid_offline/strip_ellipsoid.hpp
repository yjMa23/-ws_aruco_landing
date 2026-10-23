// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <optional>
#include <vector>
#include <Eigen/Core>

namespace aruco_precision_landing_cpp::strip_ellipsoid_offline
{
using Vector = Eigen::Matrix<double,6,1>;
using Matrix = Eigen::Matrix<double,6,6>;
struct State {Vector center{Vector::Zero()}; Matrix shape{Matrix::Identity()};};
enum class Status {kUpdated, kUnchanged, kEmpty, kFallback, kInvalid};
/** @brief 外更新证书；shape按原参数单位，D²为中心舍入误差的欧氏平方上界。 */
struct Result
{
  Status status{Status::kInvalid}; State state;
  double beta{0.}, k_lower{0.}, k_upper{0.}, center_error_square{0.};
};
struct Support {double lower{0.}, upper{0.};};
constexpr double kEta = 0x1p-20;

/** @brief 核IEEE754最近舍入/渐进下溢前提；不改变宿主浮点模式。 */
bool arithmetic_mode_valid();
/** @brief 用向上对角n·半宽²外包严格正宽box；非法/不可认证输入返回空，不修改状态。 */
std::optional<State> from_box(const Vector & center, const Vector & half_width);
/**
 * @brief 以二次条带配方和逐步区间舍入外包E(c,Q)∩{|aᵀθ−y|≤ε}。
 * @param old 六维有限/对称/SPD参数集合；a/y/ε与参数同单位，ε必须正。
 * @return 仅Updated采用新集合；Empty须严格K<0或常数矛盾，回退/非法均保留原字节。
 * @note 不修改输入，不读取GT、不改变噪声/控制；空集和失败不能被调用者当预测有效。
 */
Result update(const State & old, const Vector & a, double y, double epsilon);
/** @brief 对精确存储椭球计算向外方向支持；非法/SPD未认证或溢出返回空。 */
std::optional<Support> support(const State & state, const Vector & direction);
/**
 * @brief 对同一只读椭球批量查询方向支持，只认证一次SPD，逐方向算术与support相同。
 * @return 任一非法方向/溢出则整体返回空；不缓存外部可变引用，不修改输入或浮点模式。
 */
std::optional<std::vector<Support>> support_batch(const State & state,
  const std::vector<Vector> & directions);
}
