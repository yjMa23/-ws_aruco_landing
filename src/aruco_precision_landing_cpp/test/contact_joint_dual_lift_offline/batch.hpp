// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_square_root_joint_support_offline/witness.hpp"
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace aruco_precision_landing_cpp::joint_dual_lift_offline
{
namespace primitive=square_root_joint_support_offline;
using primitive::Problem;using primitive::Interval;using primitive::LowerWitness;using primitive::Clock;
/** @brief 原方向及公开context；只有同future/d0/sign的tau组共享锚点，其他全部singleton。 */
struct Query
{
  std::vector<double> q;
  bool future{false};
  int derivative{0},sign{1};
  double tau{0.};
};
/** @brief 当前原P上的原始乘子/raw primal、严格下界见证与向外支持界；不授控制资格。 */
struct Support
{
  bool valid{false},numeric_gate{false},transferred{false};
  int anchor_query_id{-1};
  int iterations{0};
  std::string reason;
  std::vector<double> point,weights;
  Interval rhs,upper,lower;
  LowerWitness witness;
  std::vector<Interval> columns;
};
/** @brief 严格全P点或phase外界；state为1非空/-1空/0未知，UNKNOWN不代表物理不可行。 */
struct Phase
{
  int state{0},iterations{0},support_index{-1};
  bool solved{false};
  std::string method;
  std::vector<double> point,weights;
  Interval rhs,physical_sum,lower;
  std::vector<Interval> columns;
};
/** @brief 拥有本次所有必要结果和版本；elapsed_s含批求解/认证/构造，不含外部编码。 */
struct Result
{
  bool valid{false};
  std::uint64_t revision{0};
  std::string reason;
  std::vector<Support> supports;
  Phase phase;
  double elapsed_s{0.};
  int nonzero_anchors{0},transfer_attempts{0};
  int anchor_factorizations{0},lift_factorizations{0};
  std::vector<int> anchor_query_ids;
};
/**
 * @brief 完整原模型上的固定future分组锚点与共同双重校正；仅test-only，不读GT、不发命令。
 * @details 同步只准备一次原G/h和数值行缩放；每个singleton/固定future中位锚点独立发现；future其余q共用一次完整G校正因子。
 * 不保存旧λ/基/逆。保留的猜测点必须重验当前完整P。非线程安全。
 */
class Batch
{
public:
  Batch();
  ~Batch();
  Batch(const Batch &)=delete;
  Batch & operator=(const Batch &)=delete;
  /**
   * @brief 拥有当前P并验证严格递增revision和完整坐标身份。
   * @param problem 原归一化P，n=2/7、最多2048行，单位盒由内部完整追加。
   * @param revision 单调递增版本。@param coordinates 完整坐标身份。
   * @param deadline steady_clock绝对期限，包含准备成本。
   * @throws invalid_argument 非法输入/版本；runtime_error期限或数值准备失败。
   * @note 任一失败清除可用状态，下一更高revision才可恢复。
   */
  void synchronize(const Problem & problem,std::uint64_t revision,
    const std::string & coordinates,Clock::time_point deadline);
  /**
   * @brief 同P至多20个q，先发现固定锚点、再转移future组；不补逐q求解。
   * @param queries 原坐标有限方向和context，future仅d0且同sign/tau递增；零方向不证明非空。
   * @param require_phase 是否必须有严格非空分类才能返回valid。
   * @param revision 必须等于当前版本。@param deadline 含本次全部认证的绝对期限。
   * @return 原乘子/point/外界及失败原因；失败令状态失效，更高revision同步后恢复。
   * @note 求解异常转为invalid，不隐藏重试；结果分配本身仍可能抛bad_alloc。
   */
  Result solve(const std::vector<Query> & queries,bool require_phase,
    std::uint64_t revision,Clock::time_point deadline);
private:
  struct PreparedState;
  std::unique_ptr<PreparedState> prepared_;
  Problem problem_;
  std::uint64_t revision_{0};
  bool has_revision_{false},ready_{false};
  std::string coordinates_;
  std::vector<double> guess_;
};
}
