// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_continuous_row_chord_offline/chord.hpp"
#include "../contact_demand_witness_offline/backend.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <functional>
#include <memory>
#include <string>
namespace aruco_precision_landing_cpp::physical_interpolation_offline
{
namespace c=continuous_row_chord_offline;
namespace d=demand_witness_offline;
using Json=nlohmann::json;
/** @brief 不可变同轴完整P/规格/物理曲率与两端点正负方向；构造成本属于主core。 */
struct Axis
{
  int axis{};std::size_t samples{};double origin{},a{},b{};std::array<double,3> mean{};
  std::vector<d::Model> models;std::vector<c::Specification> specs;std::vector<double> curvature;
  std::array<std::vector<double>,2> pads;
  std::array<std::array<std::vector<d::Query>,2>,2> queries;
};
/** @brief 同轴同符号现场结果及原CPJ前缀；失败不产生支持资格，所有计时相对主core。 */
struct Result
{
  bool complete{false};double upper{},lower{},begin_ms{},finish_ms{};
  int groups{},curves{},upper_calls{},lower_calls{},native_calls{},phases{};std::string journal;
};
/**
 * @brief 原真实物理曲线的|e''|界Aωmax²+|参考加速度|，不界定整个LP松弛函数。
 * @param spec 原物理幅值规格；frequency原有序有限频域；acceleration为旧参考a。
 * @return m/s²或rad/s²上界；仿射叶物理项为0，无状态副作用。
 * @throws std::exception 非法/非有限/舍入错误；不允许缩原频域或物理幅值。
 */
double physical_curvature(const c::Specification & spec,std::array<double,2> frequency,double acceleration);
/**
 * @brief 绑定同轴P/spec/版本/观测数及参考，正负方向共用原basis的一次计算。
 * @param data 含axis/models/observed；expected_samples缺省保持原171，显式值须与每叶当前历史相同。
 * @param reference 同轴二次参考；本接口不认证调用方的传感器来源。
 * @param origin/a/b 同原观测与未来有序秒，范围[0,1]。
 * @return 完整不可变输入；不消费旧point/λ/GT，不修改实际UAV。
 * @throws std::exception 坏规格/版本/时钟/不完整模型/浮点错误，整候选拒绝。
 */
Axis prepare(const Json & data,const Json & reference,double origin,double a,double b);
/** @brief 本次实际upper返回后的显式变换；默认空不改变旧路径，返回元数据须完整付费记录。 */
using UpperTransform=std::function<Json(int,const std::vector<double> &,d::Upper &,d::Clock::time_point)>;
/** @brief 默认保留eager旧日志；显式离线组合仅延迟族求值并无损编码实际权重。 */
enum class SupportExecution {Eager,DeferredSparse,InitialStrictLower,CompletedFamily};
/**
 * @brief 独占Backend/Frame求同符号a后b两完整组和物理插值，独立CPJ保存所有失败前缀。
 * @param axis 不可变当前完整P；sign仅±1；core/watchdog为共同单调CPU时钟。
 * @param transform 默认空保持旧行为；显式回调仅处理本次upper，不可借归档点/λ或跳过Frame认证。
 * @param execution 默认Eager；DeferredSparse延迟族/无损日志，InitialStrictLower另在首次发现付严格L，CompletedFamily显式启用原行非负展开，全部成本入原时钟。
 * @param owned_models 默认空保持原副本隔离；显式强引用必须指向axis.models且拥有不可变Axis，
 * Backend/Frame各持强引用但不复制P；错对象拒绝，线程工作区/完整验证/版本/失败门保持。
 * @return 完整支持或complete=false，包含全部实际调用/原日志/起止；无控制副作用。
 * @note 每线程检查RNE/FTZ/DAZ；不共享可变native工作空间，不重试失败或丢慢样本。
 */
Result solve(const Axis & axis,int sign,d::Clock::time_point core,d::Clock::time_point watchdog,const UpperTransform & transform={},SupportExecution execution=SupportExecution::Eager,
  std::shared_ptr<const std::vector<d::Model>> owned_models={});
}
