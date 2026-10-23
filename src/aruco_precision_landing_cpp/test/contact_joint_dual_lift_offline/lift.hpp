// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_square_root_joint_support_offline/newton.hpp"
namespace aruco_precision_landing_cpp::joint_dual_lift_offline
{
using Matrix=square_root_joint_support_offline::Matrix;
using Vector=square_root_joint_support_offline::Vector;
using Clock=square_root_joint_support_offline::Clock;
/** @brief 一次完整加权G分解校正同P多q的dual；不选行/存逆/截负，不授支持资格。 */
class DualLift
{
public:
  /**
   * @param g 同P完整准备G，分解/投影自行拥有，n≤8/m≤2064；构建后无需保持输入生命周期。
   * @param s/w 当前锚点正有限状态。@param deadline 含准备/分解的绝对期限。
   * @throws invalid_argument 输入非法；runtime_error舍入/期限/数值失败。
   * @note 无控制副作用，不持久化到下一revision。
   */
  DualLift(const Matrix & g,const Vector & s,const Vector & w,Clock::time_point deadline);
  /**
   * @brief 解R^T a=q−G^T w并用完整隐式Q返回w+diag(d)Q[a;0]。
   * @param q 同单位原方向。@param deadline 包含所有计算/有限核验的绝对期限。
   * @return 原始候选w，允许负值以供调用者严格拒绝；无裁剪/额外求解。
   * @throws invalid_argument 非法q；runtime_error环境/期限/数值失败。
   */
  Vector weights(const Vector & q,Clock::time_point deadline) const;
private:
  Matrix r_;
  Vector d_,w_,q0_;
  Eigen::HouseholderQR<Matrix> qr_;
};
}
