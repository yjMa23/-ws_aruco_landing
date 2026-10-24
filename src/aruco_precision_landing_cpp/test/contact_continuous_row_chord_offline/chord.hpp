// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_incremental_halfspace_offline/fixed_leaf.hpp"
#include <array>
namespace aruco_precision_landing_cpp::continuous_row_chord_offline
{
using I=joint_strip_offline::Interval;
using Specification=incremental_halfspace_offline::Specification;
/**
 * @brief 原同叶解析位置/二阶方向，保留同一u及频率乘积坐标。
 * @param spec 原n2/7规格；s为相对原reference的有限秒区间；d仅0或2。
 * @return 各归一化系数的向外区间，不含频率线性化余项，不修改P。
 * @throws std::exception 非法规格/阶次/舍入或算术错误，无控制副作用。
 */
std::vector<I> analytic(const Specification & spec,I s,int d);
/** @brief 原物理频率余项A·radius²·s²/2外包；非法规格/算术错误抛异常，不改变先验。 */
I remainder(const Specification & spec,I s);
/** @brief 原cell曲率Σsup|q''|+|旧参考a|；同一变量单位m/s²，非法数据抛异常。 */
double curvature(const Specification & spec,I s,double reference_acceleration);
/**
 * @brief 非负端点证书弦加M·Δh²·t(1−t)/2的完整闭区间最大上界。
 * @param a/b 已证同一标量端点上界，M为有限非负二阶负曲率界，width为正秒外包。
 * @return 解析凹二次最大值的向外上界；不调用求解器或截负权重。
 * @throws std::exception 非法/非有限/非最近舍入或溢出，无状态副作用。
 */
double maximum(double a,double b,double M,I width);
}
