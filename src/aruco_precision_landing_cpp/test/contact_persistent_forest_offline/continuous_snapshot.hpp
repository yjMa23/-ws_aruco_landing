// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "persistent_axis.hpp"
#include "../contact_native_continuous_offline/native_continuous.hpp"
namespace aruco_precision_landing_cpp::persistent_forest_offline
{
/**
 * @brief 对已证闭cell重用原5mm理想接触预算公式，不证明可达性或实际窗口。
 * @param angles 同一参考闭cell的yaw/roll/pitch区间，已含原角PAD，单位rad。
 * @param cell 六轴p/v/a误差；时间为[0,1]秒有序闭区间，区间必须有限。
 * @return 原四接触点最坏预算上界，单位m；不修改状态/输入或产生控制命令。
 * @throws std::exception 非法时间/区间/舍入环境或算术错误。
 */
double ideal_gap_budget(const std::array<joint_strip_offline::Interval,3> & angles,
  const native_continuous_offline::Cell & cell);
/**
 * @brief 用完整六轴同曲线/已证支持构造200闭cell，按严格kind采用原Hermite或当前Taylor外包。
 * @param axes 当前同一origin的6个complete轴；envelope为已构造的原权重表。
 * @param origin 当前coasting时钟秒；proof只增加全cell记录，不改变计算或阈值。
 * @param held_axes 默认null保持原行为；显式六轴仅作同一旧参考比较，必须同current时钟/jerk。
 * 将新误差按中点系数差平移到旧参考，不修改预测盒、实际状态或源资格。
 * @return 与kind对应的误差证明输入、四球/理想预算统计及可选cell，始终H0且非实际窗口证书。
 * @throws invalid_argument 非法/不完整六轴；区间/数值异常沿原库上抛，无状态/GT副作用。
 */
Json continuous_snapshot(const Json & axes,double origin,
  const native_continuous_offline::Envelope & envelope,bool proof,const Json & held_axes=nullptr);
}
