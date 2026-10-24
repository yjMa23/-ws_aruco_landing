// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "kernel.hpp"
#include "../contact_persistent_dual_lp_offline/transaction.hpp"
#include "../contact_square_root_joint_support_offline/witness.hpp"
#include <memory>
#include <string>
namespace aruco_precision_landing_cpp::row_cone_offline
{
/** @brief 一次真实支持及必要phase的完整原始结果，点仅为系数下界见证。 */
struct Discovery
{
  Oracle oracle;
  persistent_dual_lp_offline::Result support,phase;
  square_root_joint_support_offline::LowerWitness lower;
  bool phase_called{false};
  std::string reason;
};
/** @brief 拥有当前原P的有限真实发现器；不跨帧、不消费旧证书或产生命令。 */
class LiveBackend
{
public:
  /** @brief 复制当前不可变模型；构造成本必须纳入调用者数学时钟。 */
  explicit LiveBackend(const std::vector<Model> & models);
  ~LiveBackend();
  /**
   * @brief 在被访问原叶真实求支持，必要时求phase并构造严格原系数点。
   * @param leaf 当前模型数组下标。@param q 当前原方向，单位沿原轴及导数。
   * @param deadline 包括懒建/求解/严格点/构造的绝对期限。
   * @return 完整raw及POINT或精确MIX；任何失败admitted=false并永久失效。
   * @note 分配返回结果本身仍可能抛bad_alloc；没有对外控制副作用。
   */
  Discovery discover(int leaf,const std::vector<double> & q,Clock::time_point deadline);
  bool valid() const {return valid_;}
private:
  struct State;
  std::vector<Model> models_;
  std::vector<std::unique_ptr<State>> states_;
  bool valid_{true};
};
}
