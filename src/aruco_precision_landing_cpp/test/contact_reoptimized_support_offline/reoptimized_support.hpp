// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_cached_basis_offline/cached_basis.hpp"
#include <Eigen/Core>
#include <limits>

namespace aruco_precision_landing_cpp::reoptimized_support_offline
{
enum class Stop {kZero,kNumericOptimum,kBudget,kCycle,kNumerical};
/** @brief 数学有效支持与数值停止分列；任何Stop都不是非空/不可行/控制授权。 */
struct Result
{
  cached_basis_offline::Bound certificate;
  double final_bound{std::numeric_limits<double>::quiet_NaN()};
  bool backend_attempted{false},used_backend{false};
  native_support_offline::Result backend;
  double backend_whole_s{0.};
  Stop stop{Stop::kNumerical};
  int pivots{0},initial{-1},clipped{0};
  std::vector<double> primal;
  double max_violation{std::numeric_limits<double>::quiet_NaN()};
  double cache_s{0.},basis_s{0.},scan_s{0.},pivot_s{0.},certify_s{0.},total_s{0.};
};
/**
 * @brief 同坐标半空间问题的有界对偶基重优化会话；warm仅是数值候选。
 * @details 输入副本不被外部更改；仅同坐标追加或显式单调收紧RHS，不改A或重居中。
 * 返回上界始终由原行/显式unitbox、非负乘子和向外残差认证，不依赖primal最优。
 * 数值停止只调用一次原固定HPIPM，保留完整dual并选最小有效界；不以失效推空。
 */
class Session
{
public:
  /**
   * @brief 复制原问题，追加等价unitbox面并构建原固定缓存；不调用LP。
   * @param problem 原有限row-major A/b，n=1..7、m≤2048。
   * @param seeds 至多6个原m维非负有限dual种子；允许空。
   * @throws std::invalid_argument 非法输入；标准分配异常上抛，无控制/GT副作用。
   */
  Session(const native_support_offline::Problem & problem,
    const std::vector<std::vector<double>> & seeds);
  /**
   * @brief 原子追加同一u坐标的新面，保留原行/box索引及旧有效支持缓存。
   * @param additional 同列数有限A/b；当前原始总行数不得超过2048，空追加允许。
   * @throws std::invalid_argument 非法维度/数值/资源；分配失败沿标准异常上抛。
   * @note 先在副本完成所有分配再swap，失败不改变会话；旧缓存只作为新子集外界。
   */
  void append(const native_support_offline::Problem & additional);
  /**
   * @brief 原子收紧同A的原始行RHS，保留稳定box索引与仅作候选的暖基。
   * @param rows 互异未增广原行索引；upper同长度有限新b，逐项不大于当前b。
   * @throws invalid_argument 非法形状/索引/数值/增大RHS；分配失败上抛，原状态保持。
   * @note 旧固定Cache只作为旧超集外界；下次support按当前b重新factor和认证。
   * 不修改A/观测或实际状态，不证明非空、物理适用性或控制资格；空更新允许。
   */
  void tighten_bounds(const std::vector<int> & rows,const std::vector<double> & upper);
  /** @brief 当前原始约束的只读引用；下一次append后引用内元素可能失效。 */
  const native_support_offline::Problem & problem() const {return original_;}
  /** @brief 初始原行数；增广证书在此处插入2n个稳定box行，后续行不重新编号。 */
  int initial_rows() const {return original_rows_;}
  /** @brief 最近实际数值末基的只读行索引；只作新缓存候选，不证明可行或最优。 */
  const std::vector<int> & warm_rows() const {return warm_;}
  /**
   * @brief 传入当前稳定增广行索引作为下一次重优化候选，不证明可行或最优。
   * @param rows 恰好n个互异、非负且小于当前增广行数的索引。
   * @return 结构合法返回true并替换warm；非法返回false且原状态保持。
   * @throws 标准分配异常上抛，失败保持原warm；不改矩阵、缓存或实际状态。
   * @note support仍按当前q重新factor并检查乘子，认证和后端退出规则不变。
   */
  bool use_basis_candidate(const std::vector<int> & rows);
  /**
   * @brief 按warm/缓存/box初基切换支持面，最多100替换，保留最紧已认证上界。
   * @param objective 原n维有限q；数值容差固定1e−9，仅用于停止和候选，不缩原集合。
   * @return 最终上界/稀疏及完整后端证书、数值状态、primal诊断与含回退的实际耗时。
   * @throws std::invalid_argument 非法q；std::runtime_error 无有限可认证初始界。
   * @note 只更新该问题的warm行索引；不修改观测、实际状态或控制，不证明实时/安全。
   */
  Result support(const std::vector<double> & objective);
  /**
   * @brief 显式从旧数值可行顶点处理方向变化；原始/对偶路径共用100次替换。
   * @param objective 当前有限n维q；rows为n个互异合法稳定增广行索引。
   * @return 原行残差外向证书与完整数值诊断；initial=3表示原始候选路径。
   * @throws invalid_argument 非法q/索引在warm修改前拒绝；其它异常沿support合同。
   * @note 重新factor和全行检查；不合条件沿原对偶路径，失败仅一次固定后端。
   * 更新warm但不改原集合、实际状态或控制资格；默认support行为保持。
   */
  Result support_primal_candidate(const std::vector<double> & objective,
    const std::vector<int> & rows);
  /**
   * @brief 同一100替换/1e-9算法以long double构造基候选，仍对原binary64行向外认证。
   * @param objective 原有限n维q；不改变原输入、缓存或任何物理阈值。
   * @return 与support同型的数值状态/实际成本/证书；同样不证明非空或控制资格。
   * @throws 与support相同；只用于已定位的算术失败，调用成本不能隐藏。
   */
  Result support_precise(const std::vector<double> & objective);
private:
  template<typename Numeric> Result support_impl(const std::vector<double> & objective,
    bool allow_primal=false);
  cached_basis_offline::Cache cache_;
  native_support_offline::Problem original_;
  Eigen::MatrixXd a_;
  Eigen::VectorXd b_;
  int original_rows_{0};
  std::vector<int> warm_;
};
}
