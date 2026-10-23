// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include <Eigen/Core>
#include <array>

namespace aruco_precision_landing_cpp::cached_basis_offline
{
/** @brief 稀疏非负支持证书；size=0为unitbox，bound不证明非空/可达或控制授权。 */
struct Bound
{
  double bound{0.};
  int size{0};
  std::array<int,7> rows{};
  std::array<double,7> weights{};
};
/**
 * @brief 固定Au≤b、unitbox的只读支持缓存；持有输入副本，不跨观测版本复用。
 * @details 数值逆仅产生候选乘子；所有支持值用原A/b和向外残差认证。
 * 非最优/病态基只影响界宽，不删除原约束或修改实际状态。
 */
class Cache
{
public:
  /**
   * @brief 按最多6个原非负dual种子选独立行并缓存数值逆，不调用LP。
   * @param problem 有限row-major A/b，n=1..7、m≤2048，隐含unitbox。
   * @param seeds 各m维有限非负种子；0项允许，秩不足或非有限逆跳过该基。
   * @throws std::invalid_argument 维度、资源、非有限或负种子；标准分配异常上抛。
   * @note 拷贝原问题；无GT、在线状态或控制副作用。
   */
  Cache(const native_support_offline::Problem & problem,
    const std::vector<std::vector<double>> & seeds);
  /**
   * @brief 返回min(各基残差支持,unitbox支持)，并保存选中稀疏原行证书。
   * @param objective n维有限q；负的数值基乘子夹0，逐运算向外补偿误差。
   * @return 对原集合有效的qᵀu上界；只读且不保证最紧/非空。
   * @throws std::invalid_argument 非法q；std::runtime_error 无有限可认证候选。
   */
  Bound support(const std::vector<double> & objective) const;
  /** @brief 返回实际保留基数量（0..6），只作数值/性能诊断。 */
  std::size_t bases() const {return bases_.size();}
private:
  struct Basis {std::vector<int> rows; Eigen::MatrixXd inverse;};
  native_support_offline::Problem problem_;
  std::vector<Basis> bases_;
};
}
