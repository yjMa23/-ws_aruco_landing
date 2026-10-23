// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <string>
#include <vector>

namespace aruco_precision_landing_cpp::equivalent_rows_offline
{
namespace n=native_support_offline;
using I=joint_strip_offline::Interval;

/** @brief 原相邻正负行及正行第二列的共同递增键；不猜测观测语义。 */
struct Pair
{
  int positive{-1},negative{-1};double key{0.};
};

/** @brief 一次固定末三行蕴含尝试；失败保留实际已完成的残差和D前缀。
 * @details weights_valid=false时theta/beta无资格；has_bound=false时upper无资格。
 * 成功pop_order从1开始按整个case正栈、负栈顺序递增，失败保持-1。
 */
struct Attempt
{
  int sign{0},j{-1},i{-1},k{-1};double theta{0.},beta{0.};
  bool weights_valid{false};std::vector<I> residual;I defect,upper;
  bool has_bound{false},accepted{false};std::string reason;int pop_order{-1};
};

/** @brief 当前完整版本的等价原行子集、全部候选/失败证明及完整构图业务耗时。 */
struct Result
{
  std::vector<Pair> pairs;std::vector<Attempt> attempts;std::vector<int> retained;
  double construction_s{0.};
};

/**
 * @brief 以固定相邻行对和双符号末三行栈，严格证明可退出scan的原行。
 * @param problem 原有限row-major A/b，n=2或7、m<=2062，单位盒永远保留。
 * @param scale0 原spec.scale[0]，有限且严格为正；只用于固定候选谓词。
 * @return 正栈全流后负栈的全部尝试及升序保留ID；不调用任何solver或改输入。
 * @throws std::invalid_argument 原维度、形状、资源或非有限输入非法。
 * @throws std::runtime_error 非最近舍入；局部权重/Interval失败仅记录并保留中行。
 * @note 时间包含校验、提取、所有失败及结果对象构造；不包含调用方编码/输出。
 */
Result build(const n::Problem & problem,double scale0);
}
