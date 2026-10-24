// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include <vector>
namespace aruco_precision_landing_cpp::row_cone_offline
{
/** @brief 原行非负展开结果；unsupported/数值溢出无提案资格，不修改P或控制状态。 */
struct Expansion {bool valid{false};std::vector<int> rows;std::vector<double> weights;};
/**
 * @brief 在当前原P上核验局部反向原行或四行精确抵消，返回表达负原行的原索引。
 * @param problem 已由Frame全量核验的不可变2/7维P，显式单位盒按原顺序追加解释。
 * @param row 原行或原单位盒索引；只查±3邻域、包含row的四个连续原物理行。
 * @return 一行/三行（系数均1）或空表示不支持；不以浮点加和==0作恒等式。
 * @throws invalid_argument 形状/索引/被访问系数非法；不证明原P为空或物理不可行。
 */
std::vector<int> opposite_rows(const native_support_offline::Problem & problem,int row);
/**
 * @brief 将有符号原族系数完整转成非负原行权重；负项付所有反向展开行，重行按序累加。
 * @param ids 原族唯一非负索引；signed_weights同序有限有符号系数，不是LP dual。
 * @param opposites 各原行已按当前P验证的一行/三行表示，空只在对应负项时拒绝。
 * @return 排序的非负稀疏权重；不支持或溢出valid=false，最终仍需全原P/box残差认证。
 * @throws invalid_argument 维度/重复索引/非有限/坏表示索引；无状态或控制副作用。
 */
Expansion expand_rows(const std::vector<int> & ids,const std::vector<double> & signed_weights,
  const std::vector<std::vector<int>> & opposites);
/**
 * @brief 同一原行展开算法，复用调用者输出容量；每次进入先撤销旧valid资格。
 * @param ids 同返回接口；不得与out.rows为同一对象。
 * @param signed_weights 同返回接口；不得与out.weights为同一对象。
 * @param opposites 同返回接口的当前P精确反向表示。
 * @param out 独立拥有输出；正常入口清空，unsupported/overflow为空且无效。
 * @throws invalid_argument 坏输入或别名；别名只撤销valid并保留输入，其他异常输出为空。
 * @return 无返回值；成功out.valid=true，容器容量可保留，无控制副作用。
 */
void expand_rows(const std::vector<int> & ids,const std::vector<double> & signed_weights,
  const std::vector<std::vector<int>> & opposites,Expansion & out);
}
