// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include "newton.hpp"
#include <string>
#include <vector>
namespace aruco_precision_landing_cpp::square_root_joint_support_offline
{
using native_support_offline::Problem;
using joint_strip_offline::Interval;
/** @brief 原P、维数/资源/有限与舍入合同校验；非法输入抛异常，无控制副作用。 */
void validate_problem(const Problem & p);
/** @brief 原完整numeric≤1e−9点门，非法点返回false；不证明严格可行。 */
bool numeric_point(const Problem & p,const std::vector<double> & point);
/** @brief 同一原完整P/盒的向外点证明；过期抛异常，其余不合格返回false。 */
bool strict_point(const Problem & p,const std::vector<double> & point,Clock::time_point deadline);
/** @brief 系数点或精确(1−tau)point+tau·center的可行下界，非UAV状态。 */
struct LowerWitness
{
  bool valid{false},numeric_gate{false};
  std::string kind{"NONE"};
  std::vector<double> point,center;
  double tau{0.};
  Interval value;
};
/** @brief 拥有一个不可变原P的至多21个严格系数点，只为该P提供下界/非空见证。 */
class WitnessBank
{
public:
  /** @param p 完整原P和单位盒；复制拥有，不跨版本重绑定。非法输入抛异常。 */
  explicit WitnessBank(const Problem & p);
  /**
   * @brief 全P向外核验后接收一个binary64点，并尝试一次严格均值中心。
   * @param point 同一原系数坐标。@param deadline 包含两次核验的绝对期限。
   * @return 有限但不可行点返回false；重复点不增加容量；不修改真实状态。
   * @throws runtime_error 过期/容量耗尽；无对外控制副作用。
   */
  bool offer(const std::vector<double> & point,Clock::time_point deadline);
  /**
   * @brief 保留raw numeric门，取池点/中心及τ精确凸组合的最大向外下界。
   * @param q 原方向。@param raw 本次原始primal系数点，不能用预测中心替代。
   * @param deadline 包含全部原行比值证明与构造的绝对期限。
   * @return 无池/非法raw时valid=false；MIX仅表示精确实数组合，不round成新点。
   * @throws invalid_argument q非法；runtime_error期限或区间运算失败。
   */
  LowerWitness bound(const std::vector<double> & q,const std::vector<double> & raw,Clock::time_point deadline) const;
  std::size_t size() const {return points_.size();}
  const std::vector<double> & center() const {return center_;}
private:
  Problem problem_;
  std::vector<std::vector<double>> points_;
  std::vector<double> center_;
  std::vector<Interval> slack_;
};
}
