// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_row_cone_offline/kernel.hpp"
#include "../contact_query_slot_offline/query_slot.hpp"
#include "../contact_square_root_joint_support_offline/witness.hpp"
#include <memory>
#include <string>
namespace aruco_precision_landing_cpp::demand_witness_offline
{
using namespace row_cone_offline;
/** @brief 真实当前支持事务，原诊断完整保留；不含非空或控制资格。 */
struct Upper
{
  Oracle oracle;query_slot_offline::Result raw;std::vector<double> numeric;
  bool full_backend_certificate{false};std::string reason;double total_s{};
};
/** @brief 按需全P严格下界；phase仅本请求需要时调用一次，不重试。 */
struct Lower
{
  bool admitted{false},phase_called{false};native_support_offline::Result phase;
  square_root_joint_support_offline::LowerWitness witness;
  std::vector<Interval> point;std::vector<double> bound_raw;std::string reason;double total_s{};
};
/** @brief 只拥有不可变当前P；冷构造/全部事务计费，不是完整因果源。 */
class Backend
{
public:
  /** @param models 原当前P/版本；副本拥有，非法输入在事务中拒绝，无GT/控制副作用。 */
  explicit Backend(const std::vector<Model> & models);
  ~Backend();
  /**
   * @brief 一次原query_slot支持，无phase；原backend失败保持失败并锁存。
   * @param leaf 当前models下标；q为同一原坐标n维有限方向；deadline为含冷构造的绝对期限。
   * @return 完整原诊断及非负证书，admitted不证明非空；错误返回reason并使后续事务失败。
   * @note 不改原P/观测/实际状态，不发送命令；内部标准异常转成失败结果。
   */
  Upper upper(int leaf,const std::vector<double> & q,Clock::time_point deadline);
  /**
   * @brief 仅已实际发现的当前q可请求严格点；无点才一次原固定phase，失败锁存。
   * @param leaf/q 必须匹配最近实际upper；deadline包含全P点核验、phase及MIX。
   * @return 完整严格点外包/来源/原phase记录；错误返回admitted=false和reason。
   * @note 只更新此不可变P的见证池；内部异常转失败，无控制或GT副作用。
   */
  Lower lower(int leaf,const std::vector<double> & q,Clock::time_point deadline);
private:
  struct State;bool valid_{true};std::vector<Model> models_;std::vector<std::unique_ptr<State>> states_;
};
}
