// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_physical_interpolation_offline/physical.hpp"
#include "../contact_native_continuous_offline/native_continuous.hpp"
namespace aruco_precision_landing_cpp::demand_publication_offline
{
namespace p=physical_interpolation_offline;
using I=joint_strip_offline::Interval;
using Json=nlohmann::json;
using Mean=std::array<std::array<double,3>,6>;
/** @brief 本次同原叶/同参考的两端三导数正负U、物理曲率及jerk，非实际状态或非空证明。 */
struct Leaf
{
  int id{},axis{};std::uint64_t revision{};
  std::array<std::array<std::array<double,2>,3>,2> upper{};
  std::array<double,3> curvature{};double jerk{};
};
/**
 * @brief 原物理p/v/a误差曲线整个[0,.16]的二阶导数绝对界，保留原幅值与频域。
 * @param spec 原规格；frequency原有限有序频域；mean同一事前固定参考p/v/a。
 * @return 三界，单位m或rad的二/三/四阶导数；线性类仅p参考曲率可非零。
 * @throws std::exception 非法/非有限/舍入或溢出；不修改P或实际状态。
 */
std::array<double,3> curvature(const p::c::Specification & spec,std::array<double,2> frequency,const std::array<double,3> & mean);
/**
 * @brief 从本次每叶证明生成完整200cell，前32cell与该叶整个物理span界相交后按轴并集。
 * @param leaves 每轴至少一个当前已认证原叶；不读取旧外包。
 * @param mean 固定共同名义参考；origin原任务绝对秒，用于任务末端检查。
 * @return 所有误差/原四球/脚点5mm判定/连续run；不证明可达、采用或源资格。
 * @throws std::exception 输入缺轴/重复身份/非法区间/空交集/FP错误，整包失败，无控制副作用。
 */
Json envelope(const std::vector<Leaf> & leaves,const Mean & mean,double origin);
/** @brief 与envelope共用原cell几何及连续run统计；仅供已生成200cell，非法输入抛异常。 */
Json snapshot(const std::array<native_continuous_offline::Cell,200> & cells,const Mean & mean,double origin);
}
