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
  Oracle oracle;query_slot_offline::Result raw;std::vector<double> numeric;  // 原首个numeric诊断，不等于最终严格见证。
  bool full_backend_certificate{false};std::string reason;double total_s{};
  std::size_t initial_rows{},physical_rows{};
};
/** @brief 已付实际持久事务；raw dual保持原物理索引，稳定box位置显式记录。 */
struct ExistingUpper
{
  query_slot_offline::Result raw;std::vector<double> numeric;std::size_t initial_rows{},physical_rows{};
};
using ExistingQuery=std::function<ExistingUpper(int,const std::vector<double> &)>;
/** @brief 按需全P严格下界；phase每个不可变P至多调用一次，失败不重试。 */
struct Lower
{
  bool admitted{false},phase_called{false};native_support_offline::Result phase;
  square_root_joint_support_offline::LowerWitness witness;
  std::vector<Interval> point;std::vector<double> bound_raw;std::string reason;double total_s{};
};
/** @brief 拥有不可变当前P及严格见证池；默认冷槽或显式实际持久事务，均非完整源。 */
class Backend
{
public:
  /**
   * @param models 原当前P/版本，默认副本拥有；非法输入在事务中拒绝，无GT/控制副作用。
   * @param existing 默认空建立原冷槽；显式回调须按同一完整P/版本实际执行一次查询，
   * 返回原raw/数值提案及稳定box位置，不能注入旧档案点/λ；全部调用成本包含在upper。
   * @param owned_models 默认空仍复制；显式强引用必须指向同一models并持有不可变拥有对象，
   * 可跨符号共享P但不共享State/native工作区；错地址抛invalid_argument，无控制副作用。
   */
  explicit Backend(const std::vector<Model> & models,ExistingQuery existing={},std::shared_ptr<const std::vector<Model>> owned_models={});
  ~Backend();
  /**
   * @brief 一次原query_slot支持，无phase；原backend失败保持失败并锁存。
   * @param leaf 当前models下标；q为同一原坐标n维有限方向；deadline为含冷构造的绝对期限。
   * @return 完整原诊断及非负证书，admitted不证明非空；错误返回reason并使后续事务失败。
   * @note 不改原P/观测/实际状态，不发送命令；内部标准异常转成失败结果。
   */
  Upper upper(int leaf,const std::vector<double> & q,Clock::time_point deadline);
  /**
   * @brief 仅当前q的已付提案可请求严格点；近边界参考不足时每个原P至多一次phase，失败锁存。
   * @param leaf/q 必须匹配最近实际upper；deadline包含全P点核验、phase及MIX。
   * @return 最佳严格POINT/MIX外包及关联bound_raw/原phase记录；相等保持候选原序。
   * 原numeric、同次fallback及实际backend提案去重，最多向原21点池offer一次；
   * 未证候选仍有超原门收益且上下界不紧时，原phase点经全P严格核验后作为独立参考；
   * 不与旧中心平均，后续方向复用此单点参考。POINT仍不紧时最多试一次完整P及盒的q-ray半步，
   * 须经原numeric/strict/bound重证才择更强L；可选重证算术溢出保留原POINT，
   * 原deadline/FENV错误仍传播；不额外offer或调用LP。
   * 所有候选保持numeric/全P/期限门，错误返回admitted=false和reason。
   * @note 只更新此不可变P的见证池；内部异常转失败，无控制或GT副作用。
   */
  Lower lower(int leaf,const std::vector<double> & q,Clock::time_point deadline);
private:
  struct State;bool valid_{true};std::vector<Model> models_;std::shared_ptr<const std::vector<Model>> owned_models_;
  std::vector<std::unique_ptr<State>> states_;ExistingQuery existing_;
};
}
