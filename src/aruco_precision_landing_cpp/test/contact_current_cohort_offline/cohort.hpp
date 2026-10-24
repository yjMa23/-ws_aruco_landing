// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include "../contact_demand_witness_offline/backend.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
namespace aruco_precision_landing_cpp::current_cohort_offline
{
using Json=nlohmann::json;
using row_cone_offline::Query;
/**
 * @brief 从原spec和当前观测秒现场构造符号p/v/a方向与原padding常数外包。
 * @param model 原叶元数据，未包含档案点/λ；local为当前轴数组下标。
 * @param observed 必须等于叶当前观测秒；derivative为0..2，sign为±1。
 * @return 同原basis方向/完整版本的Query，不修改P或实际UAV状态。
 * @throws std::exception 非法形状、时钟、数值、舍入环境；无源或控制副作用。
 */
Query direction(const Json & model,int local,double observed,int derivative,int sign);
/**
 * @brief 原中点定义构造已证当前盒的Taylor描述，仅用于静态必要窗口比较。
 * @param bounds 同时刻p/v/a有限有序盒；jerk为原完整叶物理三阶界；observed为有限秒。
 * @return complete表示数学盒已齐，不代表源资格，H0且不产生控制命令。
 * @throws std::exception 非法范围/非有限/舍入环境；不改变原盒。
 */
Json axis(const native_continuous_offline::CurrentStateTaylor::Bounds & bounds,double jerk,double observed);
/**
 * @brief 遍历原200个闭cell，按连续good标志恢复全部理想必要段。
 * @param snapshot 原网格/有限端点/布尔标志的完整连续包络。
 * @return 所有[start,end]秒区间，无状态/源或控制副作用。
 * @throws std::exception 缺失cell、非法网格、类型或非有限端点。
 */
Json runs(const Json & snapshot);
}
