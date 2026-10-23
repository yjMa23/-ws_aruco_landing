// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <Eigen/QR>
#include <chrono>
namespace aruco_precision_landing_cpp::square_root_joint_support_offline
{
using Matrix=Eigen::MatrixXd;
using Vector=Eigen::VectorXd;
using Clock=std::chrono::steady_clock;
/** @brief 原不等式KKT的同一Newton方向；不含源/控制资格。 */
struct NewtonStep {Vector x,s,w;};
/**
 * @brief 对完整加权G作一次薄Householder分解，供本次predictor/corrector复用。
 * @details 不形成Gram/投影normal rhs或逆，dual方向经同一反射序列重建。
 * G为归一化系数约束，所有参数按同一原始—对偶坐标/单位。
 */
class NewtonFactor
{
public:
  /**
   * @param g 不可变完整数值G；须在本因子存活期间保持存储和内容不变。
   * @param s/w 当前正有限slack/乘子，长度为G行数。
   * @param deadline 包含加权矩阵/分解/校验的steady_clock绝对期限。
   * @throws invalid_argument 维数/非有限/非正输入；runtime_error奇异/溢出/期限/舍入环境。
   * @note 无外部状态或控制副作用，不保存其他q/revision的因子。
   */
  NewtonFactor(const Matrix & g,const Vector & s,const Vector & w,Clock::time_point deadline);
  /**
   * @brief 用隐式Q投影及上下三角求同一原KKT方向，两个rhs可重复调用。
   * @param rp/rd/rc 原始/对偶/互补残差，长度分别m/n/m。
   * @param deadline 包含求解和完整有限性核验的绝对期限。
   * @return Δx/Δs/Δw；不修改输入或任何physical状态。
   * @throws invalid_argument 输入非法；runtime_error非有限结果或过期。
   */
  NewtonStep solve(const Vector & rp,const Vector & rd,const Vector & rc,Clock::time_point deadline) const;
private:
  const Matrix & g_;
  Vector s_,d_;
  Eigen::HouseholderQR<Matrix> qr_;
  Matrix r_;
};
}
