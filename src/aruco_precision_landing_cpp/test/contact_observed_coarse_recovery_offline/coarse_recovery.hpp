// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <fstream>
#include <sstream>
#include <vector>
#include "aruco_precision_landing_cpp/gnss_rendezvous_guidance.hpp"
#include "aruco_precision_landing_cpp/visual_handover_guidance.hpp"
#include "../contact_observed_common_offline/observed_common_adapter.hpp"
#include "coarse_config.hpp"

namespace aruco_precision_landing_cpp::observed_coarse
{
/**
 * @brief sensor-only原始测量；时间为同域synthetic秒，WGS84为度/米，ENU速度为m/s。
 * @note 无deck真值、姿态或预测；不表示概率界，未来release只允许存储，不得提前消费。
 */
struct Sample
{
  double sample_s{}, release_s{};
  Wgs84Position fix;
  Eigen::Vector3d velocity_enu{Eigen::Vector3d::Zero()};
};

/**
 * @brief 深复制指定episode测量并校验完整格式和顺序，不提前消费未来行。
 * @param path 已由SHA预检的CSV；scene为原五development身份索引0..4。
 * @return 完整测量副本；缺失/非法/倒序时抛runtime_error，无控制或plant副作用。
 */
inline std::vector<Sample> read_samples(const std::string & path, int scene)
{
  std::ifstream in(path); std::string line;
  if (!in || !std::getline(in,line) || line !=
    "scene,sample_s,release_s,latitude_deg,longitude_deg,altitude_m,ve,vn,vu")
  {throw std::runtime_error("invalid GNSS measurement header");}
  std::vector<Sample> rows;
  while (std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' '); std::istringstream fields(line);
    int id; Sample r; std::string extra;
    if (!(fields >> id >> r.sample_s >> r.release_s >> r.fix.latitude_deg >>
      r.fix.longitude_deg >> r.fix.altitude_m >> r.velocity_enu.x() >>
      r.velocity_enu.y() >> r.velocity_enu.z()) || (fields >> extra) || id<0 || id>4 ||
      !std::isfinite(r.sample_s) || !std::isfinite(r.release_s) ||
      r.release_s<r.sample_s || !r.velocity_enu.allFinite() ||
      !std::isfinite(r.fix.latitude_deg) || !std::isfinite(r.fix.longitude_deg) ||
      !std::isfinite(r.fix.altitude_m))
    {throw std::runtime_error("invalid GNSS measurement row");}
    if (id!=scene) {continue;}
    if (!rows.empty() && (r.sample_s<=rows.back().sample_s || r.release_s<=rows.back().release_s))
    {throw std::runtime_error("GNSS measurement order");}
    rows.push_back(r);
  }
  if (rows.empty()) {throw std::runtime_error("missing GNSS episode");}
  return rows;
}

/**
 * @brief test-only粗恢复/重捕获状态；只消费带时间戳测量和当前UAV/视觉估计。
 * @details 原GNSS/视觉primitive负责校验和限幅；失效时只爬升，不生成forecast或certificate。
 * 构造输入深复制；非法地理原点抛runtime_error。更新修改本实例历史，不采用控制或推进plant。
 */
class Recovery
{
public:
  enum class Mode {Visual, Gnss, Reacquire, Abort};
  /** @brief 构造独立任务历史；samples非法时抛runtime_error，不发布或采用控制。 */
  explicit Recovery(std::vector<Sample> samples) : samples_(std::move(samples)),
    gnss_(coarse_config::gnss()), visual_(coarse_config::visual())
  {
    for (std::size_t j=0;j<samples_.size();++j) {
      const auto & r=samples_[j];
      if (!std::isfinite(r.sample_s) || !std::isfinite(r.release_s) || r.sample_s<0. ||
        r.release_s<r.sample_s || !GeodeticConverter::create(r.fix) || !r.velocity_enu.allFinite() ||
        (j && (r.sample_s<=samples_[j-1].sample_s || r.release_s<=samples_[j-1].release_s)))
      {throw std::runtime_error("invalid GNSS sample sequence");}
    }
    if (!gnss_.set_local_reference(coarse_config::reference()))
    {throw std::runtime_error("invalid GNSS local reference");}
  }
  /**
   * @brief 仅消费release≤now的测量，按原GNSS门更新接纳/拒绝与采样身份。
   * @param now 同一synthetic时钟的单调秒；非法/倒退时抛runtime_error。
   * @note 更新GNSS历史但不清除Abort，不发布目标；拒绝测量不刷新身份。
   */
  void consume(double now)
  {
    if (!std::isfinite(now) || now<previous_now_) {throw std::runtime_error("GNSS clock reversal");}
    previous_now_=now;
    while (next_<samples_.size() && samples_[next_].release_s<=now) {
      const auto & r=samples_[next_++];
      if (r.sample_s>now || now-r.sample_s>coarse_config::gnss().fix_timeout_s ||
        !gnss_.ingest_fix(r.fix,r.release_s) || !gnss_.ingest_velocity_enu(r.velocity_enu,r.release_s))
      {++rejected_;continue;}
      last_sample_=r.sample_s;last_release_=r.release_s;++accepted_;
    }
  }
  /**
   * @brief 用原失效门、GNSS一致性和当前body反馈决定视觉/粗恢复/重捕获状态。
   * @param f 原当前视觉帧；body为已校验的当前NED body里程计，m/mps和FRD→NED q。
   * @param had_qualified 是否已有合格视觉采用；cache_covers_tick为原缓存覆盖当前整tick。
   * @return 仅Visual返回true；调用方仍须原H1与Coverage门，false可为恢复或Abort。
   * @note 修改本实例阶段/计时，不重新标旧预测、不采用控制或推进plant；Abort锁存。
   */
  bool visual_allowed(const observed_common::Frame & f, const NativeExecutionState & body,
    bool had_qualified, bool cache_covers_tick)
  {
    released_visual_=false;
    if (mode_==Mode::Visual && had_qualified && !f.continuous_accepted &&
      (!cache_covers_tick || (f.quality_observation_age &&
      *f.quality_observation_age>coarse_config::visual().visual_loss_short_timeout_s)))
    {enter(body);}
    if (mode_==Mode::Visual || mode_==Mode::Abort) {return mode_==Mode::Visual;}
    const auto g=estimate(f.origin_time);
    if (!g || !gnss_.ready(f.origin_time)) {mode_=Mode::Abort;return false;}
    const bool fresh=f.continuous_accepted && visual_.consistent_with_gnss(f.coarse.front().p,g->position_ned);
    if (!fresh) {mode_=Mode::Gnss;handover_begin_=-1.;return false;}
    if (mode_==Mode::Gnss) {mode_=Mode::Reacquire;handover_begin_=f.origin_time;}
    if (f.origin_time-handover_begin_>=coarse_config::visual().handover_duration_s &&
      std::abs(body.position_ned_m.z()-ceiling_z_)<=coarse_config::z_tolerance &&
      (body.position_ned_m.head<2>()-f.coarse.front().p.head<2>()).norm()<=coarse_config::xy_tolerance)
    {mode_=Mode::Visual;released_visual_=true;++reentries_;return true;}
    return false;
  }
  /**
   * @brief 从已校验的当前body高度建立连续爬升参考；Abort时不产生状态变化。
   * @param body 当前NED body里程计，位置m；调用方负责原COM→B和有限性校验。
   * @note 更新阶段/参考/计数，不reset真实状态；调用方采用粗控制时废弃旧certificate。
   */
  void enter(const NativeExecutionState & body)
  {
    if (mode_==Mode::Abort) {return;}
    mode_=Mode::Gnss;z_reference_=body.position_ned_m.z();
    ceiling_z_=std::min(z_reference_,-coarse_config::rendezvous_altitude);
    handover_begin_=-1.;++entries_;
  }
  /**
   * @brief 仅在粗恢复/重捕获阶段生成原native POSITION输入，不越过Abort。
   * @param f 当前同域视觉帧，仅新合格视觉可参与重捕获；previous_target为实际旧水平目标m。
   * @return 合法POSITION目标；非恢复状态或GNSS不可用返回nullopt，后者锁存Abort。
   * @note 更新内部参考和诊断，不发布/采用控制或推进plant；NED z参考仅爬升/保持。
   */
  std::optional<trajectory_setpoint_s> target(const observed_common::Frame & f,
    const Eigen::Vector2d & previous_target)
  {
    if (!active()) {return std::nullopt;}
    const auto g=estimate(f.origin_time);
    if (!g || !gnss_.ready(f.origin_time)) {mode_=Mode::Abort;return std::nullopt;}
    Eigen::Vector2d desired=g->position_ned.head<2>();
    Eigen::Vector2d velocity=g->velocity_ned.head<2>();
    if (mode_==Mode::Reacquire && f.continuous_accepted) {
      const auto alpha=visual_.handover_alpha(f.origin_time-handover_begin_);
      if (!alpha) {mode_=Mode::Abort;return std::nullopt;}
      desired=(1.-*alpha)*desired+*alpha*f.coarse.front().p.head<2>();
      velocity=(1.-*alpha)*velocity+*alpha*f.coarse.front().v.head<2>();
    }
    last_previous_target_=previous_target;
    const auto limited=gnss_.limit_target_xy(previous_target,desired,.05);
    if (!limited) {mode_=Mode::Abort;return std::nullopt;}
    const double previous_z=z_reference_;
    z_reference_=std::max(ceiling_z_,z_reference_-.05*coarse_config::recovery_rate);
    trajectory_setpoint_s sp{};
    sp.position[0]=limited->x();sp.position[1]=limited->y();sp.position[2]=z_reference_;
    sp.velocity[0]=velocity.x();sp.velocity[1]=velocity.y();
    sp.velocity[2]=(z_reference_-previous_z)/.05;
    last_target_={sp.position[0],sp.position[1],sp.position[2]};return sp;
  }
  /** @brief 只读当前新鲜GNSS测量；now为同域秒，过期/非法返回nullopt，未宣称稳定或概率资格。 */
  std::optional<DeckGnssEstimate> estimate(double now) const
  {
    if (last_sample_<0. || now<last_sample_ || now-last_sample_>coarse_config::gnss().fix_timeout_s)
    {return std::nullopt;}
    return gnss_.estimate(now);
  }
  Mode mode() const {return mode_;}
  bool active() const {return mode_==Mode::Gnss || mode_==Mode::Reacquire;}
  bool aborted() const {return mode_==Mode::Abort;}
  bool released_visual() const {return released_visual_;}
  int entries() const {return entries_;}
  int reentries() const {return reentries_;}
  /**
   * @brief 输出当前测量身份、阶段和参考诊断，未来测量不进入当前值。
   * @param out 调用方设定17位精度的流；tick/now为当前索引和synthetic秒。
   * @note 只修改输出流，I/O错误按流配置传播；不发布目标或修改控制历史。
   */
  void log(std::ostream & out,int tick,double now) const
  {
    const auto g=estimate(now);
    out << "{\"tick\":" << tick << ",\"now\":" << now << ",\"mode\":" << int(mode_)
      << ",\"consumed\":" << next_ << ",\"accepted\":" << accepted_ << ",\"rejected\":" << rejected_
      << ",\"last_sample\":" << last_sample_ << ",\"last_release\":" << last_release_
      << ",\"entries\":" << entries_ << ",\"reentries\":" << reentries_
      << ",\"released_visual\":" << released_visual_ << ",\"gnss_ready\":" << bool(g && gnss_.ready(now))
      << ",\"z_reference\":" << z_reference_ << ",\"ceiling_z\":" << ceiling_z_ << ",\"target\":["
      << last_target_.x() << ',' << last_target_.y() << ',' << last_target_.z() << "],\"previous_target\":[" << last_previous_target_.x() << ',' << last_previous_target_.y() << "],\"gnss\":";
    if (!g) {out << "null";}
    else {out << '[' << g->position_ned.x() << ',' << g->position_ned.y() << ',' << g->position_ned.z()
      << ',' << g->velocity_ned.x() << ',' << g->velocity_ned.y() << ',' << g->velocity_ned.z() << ']';}
    out << "}\n";
  }
private:
  std::vector<Sample> samples_;std::size_t next_{0};
  GnssRendezvousGuidance gnss_;VisualHandoverGuidance visual_;
  Mode mode_{Mode::Visual};int accepted_{0},rejected_{0},entries_{0},reentries_{0};
  double last_sample_{-1.},last_release_{-1.},previous_now_{-1.};
  double z_reference_{0.},ceiling_z_{0.},handover_begin_{-1.};bool released_visual_{false};
  Eigen::Vector2d last_previous_target_{Eigen::Vector2d::Zero()};
  Eigen::Vector3d last_target_{Eigen::Vector3d::Zero()};
};
}  // namespace aruco_precision_landing_cpp::observed_coarse
