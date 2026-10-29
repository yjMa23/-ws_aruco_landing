// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_demand_publication_offline/envelope.hpp"
#include <functional>
namespace aruco_precision_landing_cpp::global_position_publication_offline
{
namespace old=demand_publication_offline;
namespace p=physical_interpolation_offline;
namespace d=demand_witness_offline;
using I=joint_strip_offline::Interval;
using Json=nlohmann::json;
using Clock=d::Clock;
using Mean=old::Mean;
using Admission=std::function<void()>;
struct AxisResult;
/** @brief 原分区准备、拥有P/Backend及全部实际计数；不含归档缓存或源资格。 */
struct Owner
{
  int index{},axis{-1},local{},count{};bool ready{false};std::int64_t begin_ns{},ready_ns{};
  int upper_calls{},lower_calls{},native_calls{},phases{};std::string journal;
private:
  std::shared_ptr<const p::Axis> prepared;std::unique_ptr<d::Backend> backend;
  std::vector<std::array<double,2>> frequencies;
  bool consumed{false};
  friend Owner prepare(const Json &,const Json &,int,Clock::time_point,Clock::time_point,const std::string &,const Admission &,d::ExistingQuery);
  friend AxisResult transact(const Json &,int,const std::vector<Owner *> &,Clock::time_point,Clock::time_point,const std::string &,const Admission &);
};
/** @brief 本次端点非负上界及原物理导数外界，NED米/弧度，非实际UAV状态。 */
struct Leaf
{
  int id{},axis{};std::uint64_t revision{};std::array<std::array<double,2>,2> upper{};
  double curvature{},jerk{};I acceleration;
};
/** @brief 完整全轴需求结果及逐记录失败前缀；所有时钟相对同一core。 */
struct AxisResult
{
  bool complete{false};int axis{},groups{},coefficients{};std::int64_t begin_ns{},finish_ns{};
  std::vector<Leaf> leaves;std::string journal;
};
/**
 * @brief 从本次白名单P/spec按原成员构造强拥有Axis/Backend，默认冷准备，全付费。
 * @param input 原观测/二次参考/P；assignment原分区身份；index为主映射下标。
 * @param core/deadline 同一单调时钟起点/绝对期限；path空则内存，非空必须为新CPJ路径。
 * @param before_write 可选资源接纳门，每完整普通记录前调用；失败封口使用调用方预留，不再触门。
 * @param existing 默认空保持冷Support；显式回调按assignment成员顺序的局部下标查询
 * 本次同P/版本的实际持久事务，返回原raw/数值提案与稳定box元数据，不得注入归档值。
 * @return ready或锁存失败及完整前缀；不借旧点/λ、无GT或控制副作用。
 * @throws runtime_error 已有目标或写失败；内部输入/数学错误记入失败前缀，不重试。
 */
Owner prepare(const Json & input,const Json & assignment,int index,Clock::time_point core,Clock::time_point deadline,const std::string & path={},const Admission & before_write={},d::ExistingQuery existing={});
/**
 * @brief 汇齐原完整axis，以全轴Frame四组p需求和1088中本轴无发现系数提案发布。
 * @param owners 原分区对象，函数独占本轴Backend；其它轴不共享可变状态。
 * @param input/axis 原完整输入/轴0..5；core/deadline/path同prepare。
 * @param before_write 可选资源接纳门，语义同prepare；默认不改变原路径。
 * @return 完整或锁存失败；global leaf到owner/local leaf明确映射，全P复制和全部输出付费。
 * @throws runtime_error 已有文件或写失败；不恢复失败Frame/Backend，不授源或控制资格。
 */
AxisResult transact(const Json & input,int axis,const std::vector<Owner *> & owners,Clock::time_point core,Clock::time_point deadline,const std::string & path={},const Admission & before_write={});
/**
 * @brief 物理误差凹弦在原cell的解析最大外界，θ=t/.16，保留端点及驻点。
 * @param a/b 两端同符号支持上界；M≥0为|f''|界；period⊂[0,.16]为相对秒。
 * @return 外向binary64上界；非法/非有限/舍入环境错误抛异常，无状态副作用。
 */
double restricted(double a,double b,double M,I period);
/**
 * @brief 用端点积分恒等式及|f''|上界外包原cell的真实误差速度。
 * @param a/b τ=0/.16的误差位置区间E0/EH，单位m或rad，非实际UAV状态。
 * @param M 原|f''|有限非负界，单位m/s²或rad/s²；period为[0,.16]内相对秒cell。
 * @return (EH−E0)/H加原二次积分余项的外向区间，单位m/s或rad/s。
 * @throws std::exception 非法域/非有限/FP环境或区间算术失败，无状态副作用。
 */
I secant(I a,I b,double M,I period);
/**
 * @brief 本次全部叶前32cell逐叶物理p/v/a并集，后168cell联合盒Taylor，完整原几何。
 * @param leaves 全六轴当前叶及两端点非负证明上界；mean/origin原固定参考/绝对任务秒。
 * @return 原200cell/四球/5mm/连续run；不证明实际可达/采用/接触成功。
 * @throws std::exception 缺轴/重复身份/非法区间/FP错误整包失败；不修改实际状态。
 */
Json envelope(const std::vector<Leaf> & leaves,const Mean & mean,double origin);
}
