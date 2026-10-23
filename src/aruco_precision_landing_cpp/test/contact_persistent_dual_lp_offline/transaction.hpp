// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace aruco_precision_landing_cpp::persistent_dual_lp_offline
{
using native_support_offline::Problem;
using joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
/** @brief 当前原模型上的独立向外证书；phase state为1非空/-1空/0未知。 */
struct Certificate
{
  Interval rhs;
  std::vector<Interval> columns;
  Interval upper,physical_sum,phase_lower;
  bool has_phase_lower{false};
  int state{0};
};
/** @brief 拥有本次raw及证书；valid不代表预测源、控制授权或实际可达。 */
struct Result
{
  bool valid{false},native_called{false},budget{false},deadline{false},callback_error{false};
  std::uint64_t revision{0};
  int status{-1};
  long long iterations{0};
  std::string reason;
  std::vector<double> library_weights,weights,primal;
  std::vector<int> library_to_canonical,basis,basis_rows;
  Certificate certificate;
  double total_s{0.};
};
/** @brief 同步操作的实际生命周期及耗时；rebuild不包含后续懒建成本。 */
struct Update
{
  std::string operation;
  std::size_t appended_rows{0};
  double total_s{0.};
};
/**
 * @brief 单个完整key的持久转置LP事务，support/phase分别按需拥有原生对象。
 * @details 所有原A/b及unitbox保留，不使用旧乘子或其他后端；不读取GT或发命令。
 * 对象不可跨线程并发调用。失败令状态无效，下一更高revision同步才可恢复。
 */
class Transaction
{
public:
  Transaction();
  ~Transaction();
  Transaction(const Transaction &)=delete;
  Transaction & operator=(const Transaction &)=delete;
  /**
   * @brief 验证完整输入，再更新目标/追加列或重建，拥有当前问题副本。
   * @param problem 原归一化binary64 P，n=2/7及最多2048物理行。
   * @param revision 严格递增版本；coordinates为完整坐标身份，变化必须重建。
   * @param deadline steady_clock绝对期限，包含本次同步成本。
   * @return 实际操作与耗时，无source资格。
   * @throws invalid_argument 输入/版本非法；runtime_error期限/API失败；均清失效状态。
   */
  Update synchronize(const Problem & problem,std::uint64_t revision,
    const std::string & coordinates,Clock::time_point deadline);
  /**
   * @brief 对当前revision的新q实际求解并重核完整numeric及原模型非负残差证书。
   * @param q 同原坐标有限方向；零方向只给零上界，不证明非空。
   * @param revision 必须等于当前版本。@param deadline 包含懒建/求解/读取/认证的绝对期限。
   * @return 拥有本次raw/原始库基/稳定映射及向外证书；异常转为无效reason。
   * @note 不抛求解异常；分配返回结果本身时仍可能抛bad_alloc，无控制副作用。
   */
  Result support(const std::vector<double> & q,std::uint64_t revision,Clock::time_point deadline);
  /** @brief 当前完整P的实际phase及严格分类；输入、返回、期限和异常合同同support。 */
  Result phase(std::uint64_t revision,Clock::time_point deadline);
private:
  struct Model;
  std::unique_ptr<Model> support_,phase_;
  Problem problem_;
  std::string coordinates_;
  std::uint64_t revision_{0};
  bool ready_{false},has_revision_{false};
  void invalidate() noexcept;
  Result query(const std::vector<double> & q,std::uint64_t revision,
    Clock::time_point deadline,bool phase);
};
}
