// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace aruco_precision_landing_cpp::correlated_union_offline
{
using native_support_offline::Problem;
using joint_strip_offline::Interval;
/** @brief 拥有完整原P的单叶；id稳定，axis0..2为m、3..5为rad，revision允许0。 */
struct Model {int id{},axis{};std::uint64_t revision{};Problem problem;};
/** @brief 当前帧原目标；leaf为数组下标，constant保持原精确和的外包。 */
struct Query {int leaf{};std::uint64_t revision{};std::vector<double> q;Interval constant;};
/** @brief 已付回放oracle；lower必须由外部严格原点证明，不能当实时免费输入。 */
struct Oracle {std::vector<double> weights;Interval lower;};
/** @brief 当前完整行序的稀疏非负λ；零行权重隐式为0，包含原P后追加的±单位盒。 */
struct Weight {int row{};double value{};};
/** @brief 池来源：source≥0为本组已访问原叶，-1为零，-2/-3为原倒数两行。 */
struct Pool {int source{};std::vector<Weight> weights;};
/** @brief 一叶的最终原单位盒残差证书，不是父节点可行点或控制资格。 */
struct Proof {int leaf{},pool{};double upper{};std::vector<Interval> residual;};
/** @brief 访问顺序与当时界；lower来自该原叶oracle，before为访问前该叶U。 */
struct Visit {int leaf{},pool{};double before{},lower{};};
/** @brief 完整组输出，所有原叶各有证书；math_ms含实际全部池投影及试算。 */
struct Result
{
  std::vector<Pool> pools;std::vector<Proof> proofs;std::vector<Visit> visits;
  double lower{},upper{},math_ms{};bool tight{false};
};
/**
 * @brief 原叶内保留仿射关联后取并集max，当前帧投影不跨版本复用。
 * 失败使帧失效，只能用更高generation和严格向前观测恢复；无控制采用接口。
 */
class Frame
{
public:
  /**
   * @brief 复制并核验原完整P；不构造坐标逆、父节点松弛或修改真实状态。
   * @param generation 严格递增帧代数，失败不回退。
   * @param observed 观测秒，严格晚于已处理观测。
   * @param now 当前调用秒，不回退且0≤now-observed≤.05。
   * @param deadline 当前帧期限秒，不早于now。
   * @param models 完整原叶，n2/7、原行≤2048、总数1..4096。
   * @throws runtime_error 输入/环境/时钟非法，整帧失效，无控制副作用。
   */
  void synchronize(std::uint64_t generation,double observed,double now,double deadline,
    const std::vector<Model> & models);
  /**
   * @brief 以零/原末两行和有限现场访问的非负λ逐叶认证，再取全局上界。
   * @param queries 同axis且同n/原行数的全部原叶方向/常数/版本。
   * @param oracle 仅访问首叶或当前最大U未访问叶时调用；抛错不重试。
   * @param now 同synchronize秒制时钟，不回退、过期或超期。
   * @return 全部证书、访问和全局gap；tight=false使frame失效，不授予控制资格。
   * @throws runtime_error 非有限/负λ/版本/覆盖/时钟/下界矛盾，整帧失效。
   */
  Result solve(const std::vector<Query> & queries,const std::function<Oracle(int)> & oracle,double now);
  bool valid() const {return valid_;}
private:
  bool valid_{false};std::uint64_t generation_{};
  double observed_{-std::numeric_limits<double>::infinity()},last_{-std::numeric_limits<double>::infinity()},deadline_{};
  std::vector<Model> models_;
};
}
