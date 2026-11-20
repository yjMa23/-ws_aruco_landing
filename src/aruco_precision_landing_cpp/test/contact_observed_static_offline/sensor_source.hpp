// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "physical_forecast.hpp"
#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <memory>
#include <random>

namespace aruco_precision_landing_cpp::observed_static_offline
{
using Json=nlohmann::json;
/**
 * @brief 将原200cell平移速度外包与同P当前状态Taylor整cell证书取交。
 * @param publication 原strip完整200cell；reference_axes为同origin六轴当前p/v/a/J/mean证据。
 * @param strip_mean 原固定6×3二次参考；origin为同域当前绝对秒，必须与全部参考逐值相等。
 * @return 仅三个平移速度区间收紧并由原snapshot重算四球；p/a/角通道和网格不变。
 * @throws std::exception 非有限、时钟/中心/维度/网格错配、非法J或空交集时拒绝。
 * @note 纯数值变换，无IO/ENV/P/query/控制副作用；完整P证书仍由Source及独立reader另验。
 */
Json intersect_current_translation_velocity(const Json & publication,const Json & reference_axes,
  const Json & strip_mean,double origin);
/**
 * @brief 把固定首body匀速参考的完整cell误差外向运输到已舍入NED参考。
 * @details δp=m0+b0+v0(origin-t0)-w0、δv=m1+v0-w1均用原区间算子；
 * 整cell加δp+hδv/δv，复制加速度，随后复用原snapshot重算四球，不能以PAD替代残差。
 * @param publication 原完整200cell；strip_mean/world_mean为6×3参考，后者只允许平移p/v补回。
 * @param anchor 首个有效图像的time_s/body_position_ned/body_velocity_ned；origin当前绝对秒。
 * @return world_publication与显式coordinate_rounding残差证据，不提供来源注册或控制资格。
 * @throws std::exception 非法维度/时钟/参考/区间/舍入环境时拒绝，原输入不变。
 */
Json to_world_publication(const Json & publication,const Json & strip_mean,const Json & world_mean,
  const Json & anchor,double origin);
/**
 * @brief 为本帧明确请求且原ready的纯helper结果补回world并封唯一end，不修改原出版字段。
 * @param frame 新建本帧结果，含origin/sequence/ready/failed/physical_refinement_requested。
 * @param anchor 本帧沿用的首body位置/速度锚；build为同帧已审纯数学helper调用。
 * @param emit/admit 原Source实际日志与资源回调；异常原样上抛，由Source原fail latch处理。
 * @throws std::exception 坏身份/重复块/非有限/FP/world/资源或写入失败；不挂入partial block。
 * @note 关闭、未ready或已failed不调用build；不生成qhat、ZXY改进球、来源或控制资格。
 */
void append_physical_refinement(Json & frame,const Json & anchor,
  const std::function<PhysicalForecast()> & build,const std::function<void(Json)> & emit,
  const std::function<void()> & admit);
/** @brief 原development STATIC传感器，唯一真值入口是当前图像时刻body状态。 */
class Sensor
{
public:
  Sensor();
  /**
   * @brief 固定seed/noise/dropout生成原NED观测并用同刻exact odometry转换原strip。
   * @param tick 必须顺序0..600；body_position/body_velocity为同刻body-origin NED米/米每秒。
   * @return 原始观测、固定首参考、六轴strip值/误差与yaw重获身份；缺图仍消费原六次随机数。
   * @throws invalid_argument 非法输入在随机序列修改前拒绝；区间/分配错误上抛。
   */
  Json sample(int tick,const Eigen::Vector3d & body_position,const Eigen::Vector3d & body_velocity);
private:
  std::mt19937 random_;int phase_{},next_tick_{},generation_{};
  bool anchored_{false};double first_time_{},last_visible_{},last_yaw_{};
  Eigen::Vector3d first_body_{Eigen::Vector3d::Zero()},first_velocity_{Eigen::Vector3d::Zero()};
};

/** @brief 当前观测持久森林和完整端点出版路径；始终未注册、不授予控制或实时资格。 */
class Source
{
public:
  /** @param compute_budget_s 每帧实际单调时钟计算预算，不能改变模型时间或物理门。 */
  explicit Source(double compute_budget_s=60.);
  ~Source();
  Source(const Source &)=delete;
  Source & operator=(const Source &)=delete;
  /**
   * @brief 因果追加当前样本，复用完整Axis与global publication并保存完整失败前缀。
   * @param journal_directory 必须是本轮run root下未存在的帧目录；run root由环境变量指定。
   * @param physical_refinement 默认false；仅原完整出版ready后请求本帧额外数学，不能授ENTRY资格。
   * @return ready/failed/reason、观测身份、当前参考、完整input/publication及文件路径。
   * ready仅表示数值出版完整，source_registered始终false；等待历史不算数学失败。
   * @throws 分配或封口IO失败可上抛；其它异常锁存failed，不允许恢复重用。
   */
  Json step(int tick,const Eigen::Vector3d & body_position,const Eigen::Vector3d & body_velocity,
    const std::filesystem::path & journal_directory,bool physical_refinement=false);
private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
}
