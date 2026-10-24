// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_physical_interpolation_offline/physical.hpp"
namespace aruco_precision_landing_cpp::paired_basis_offline
{
namespace d=demand_witness_offline;
using I=joint_strip_offline::Interval;
/** @brief 原行对数值基；只保存原索引/缩放，不改变原P或其未配对行。 */
struct Preparation
{
  bool ready{false};std::string reason;std::vector<std::array<int,2>> pairs;
  std::vector<double> scale;double total_s{};
};
/** @brief 当前q的非负原行/全box残差证书；失败没有upper资格，不产生控制副作用。 */
struct Result
{
  bool valid{false},unitbox{false};std::string reason;std::vector<int> rows;
  std::vector<double> weights,signed_coefficients;std::vector<I> residual;double upper{},total_s{};
};
/** @brief 借用不可变当前P的固定行对基，两端点/符号只解实际q；无档案/GT或原生LP。 */
class Basis
{
public:
  /**
   * @brief 精确正负行及原单位盒分组，最紧原rhs归属，固定列主元QR选n个行对。
   * @param model 调用期间必须保持不可变；原2/7维P/版本，单位为归一化系数。
   * @param deadline 完整准备CPU期限；所有扫描/构造/QR开销属于本次调用。
   * @throws std::exception 原P/浮点环境/期限非法；数值秩或缩放失败记为单位盒回退。
   * @note 不删除未配对约束，不认证P非空，不提供任何采用资格。
   */
  Basis(const d::Model & model,d::Clock::time_point deadline);
  const Preparation & preparation() const {return prepared_;}
  /**
   * @brief 按真实q求有符号组合，负项完整转移到反向原行，原P/box重核全部残差。
   * @param query 原q/版本/常数；leaf由调用者绑定当前model下标。
   * @param deadline 包含数值解/映射/认证的CPU期限。
   * @return 非负证书或valid=false/原因；准备失败使用显式原单位盒，不隐藏保守性。
   */
  Result support(const d::Query & query,d::Clock::time_point deadline) const;
private:
  const d::Model & model_;Preparation prepared_;Eigen::ColPivHouseholderQR<Eigen::MatrixXd> factor_;
};
}
