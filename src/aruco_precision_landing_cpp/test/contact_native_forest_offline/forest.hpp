// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_incremental_halfspace_offline/fixed_leaf.hpp"
#include <nlohmann/json.hpp>
#include <functional>
#include <memory>
namespace aruco_precision_landing_cpp::native_forest_offline
{
using Json=nlohmann::json;
using History=std::vector<incremental_halfspace_offline::Measurement>;
/** @brief 拥有固定因果快照及原DFS状态的可续森林；不提供当前预测或控制资格。 */
class Builder
{
public:
  /**
   * @brief 复制原历史/回调，不求解节点；原模型/节点顺序/停止门保持。
   * @param axis 原0..5通道；history有限正误差、严格因果、原30s内至少4点。
   * @param origin 不早于最新观测的秒；emit接收完整原节点，异常使builder锁存失败。
   * @throws invalid_argument 非法快照；分配异常上抛，无GT/控制副作用。
   */
  Builder(int axis,const History & history,double origin,std::function<void(const Json &)> emit);
  ~Builder();
  /**
   * @brief 至多执行一个完整原节点或最终名义/summary，不在LP内部抢占。
   * @return 有工作则true，终态幂等false；done前result不可消费。
   * @throws 原求解/回调/算术异常沿用并锁存；后续step拒绝重跑失败节点。
   */
  bool step();
  /** @brief 完整summary已经形成才true；数学complete仍须单独检查。 */
  bool done() const;
  /** @brief 终态只读summary，未完成抛logic_error；不修改真实状态或授权控制。 */
  const Json & result() const;
private:
  struct State;std::unique_ptr<State> state_;
};
/** @brief 本机binary64 row-major A紧接b的SHA256，仅作已构造矩阵身份审计。 */
std::string stored_matrix_sha256(const native_support_offline::Problem & p);
/**
 * @brief 复用原同坐标phase拟合与首锚截距居中，得到一致的连续名义曲线。
 * @param spec 已资格的物理坐标/scale；history为同坐标严格因果正误差观测。
 * @param origin 当前秒，不早于最新观测；target为首锚的有限居中值。
 * @return 原status/primal/实际成本/曲线；无效求解不提供曲线，不声称名义在可行集合中。
 * @throws invalid_argument 非法时序/有限值/维度；原区间/求解异常沿用，无控制/GT副作用。
 */
Json fit_nominal_curve(const incremental_halfspace_offline::Specification & spec,
  const History & history,double origin,double target);
/**
 * @brief 在原完整频率/节点预算内构造单轴森林，输出全部已消费证书及连续曲线。
 * @param axis x/y/z/yaw/roll/pitch=0..5；history原30s内严格有序观测与正误差。
 * @param origin 当前时钟，不早于历史；emit顺序接收节点证据，不读取GT或修改状态。
 * @return 完整并集/曲线/计数；预算或操作失败返回complete=false，不构造虚假窗口。
 * @throws 非法输入/分配/算术异常沿标准异常上抛，调用者需保留case失败。
 * @note H0；数值失败与数学外包分列，不能将成功支持解释为非空或控制资格。
 */
Json solve_axis(int axis,const History & history,double origin,const std::function<void(const Json &)> & emit);
}
