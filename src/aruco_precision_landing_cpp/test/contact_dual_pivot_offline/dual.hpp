// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_physical_interpolation_offline/physical.hpp"
namespace aruco_precision_landing_cpp::dual_pivot_offline
{
namespace d=demand_witness_offline;
using I=joint_strip_offline::Interval;
/** @brief 原行非负提案及完整box残差；数值停止不提供最优性/控制采用资格。 */
struct Result
{
  bool valid{false},unitbox{true};std::string reason;int steps{};
  std::vector<int> rows,basis_rows;std::vector<double> weights;std::vector<I> residual;
  double upper{},initial_upper{},total_s{};
};
/** @brief 借用不可变当前原P，缓存全部原行及单位盒；不借档案点/乘子，不修改原约束。 */
class Polytope
{
public:
  /**
   * @brief 校验原2/7维P/浮点环境，复制全部原行及原单位盒到方向求解缓存。
   * @param model 终生必须保持不可变的当前P/版本；归一化系数单位。
   * @param deadline 完整准备CPU期限，扫描/分配成本全部计入。
   * @throws std::exception 原P/模型标识/浮点环境非法或超时；没有控制副作用。
   */
  Polytope(const d::Model & model,d::Clock::time_point deadline);
  double preparation_s() const {return preparation_s_;}
  /**
   * @brief 从单位盒非负证书作有限原行换基，每个候选重核完整残差并保留最小认证U。
   * @param query 原查询q/版本/外包常数，误差目标为m或rad；不接收外置L/point/基。
   * @param deadline 全部扫描/分解/证书/异常成本CPU期限，过期返回valid=false。
   * @return 至多512次分解的实际原行非负证书/停止原因；不是严格LP最优或物理可行证明。
   */
  Result support(const d::Query & query,d::Clock::time_point deadline) const;
private:
  Result certify(const d::Query & query,const std::vector<int> & basis,const Eigen::VectorXd & weights) const;
  const d::Model & model_;Eigen::MatrixXd columns_;Eigen::VectorXd bounds_;double preparation_s_{};
};
}
