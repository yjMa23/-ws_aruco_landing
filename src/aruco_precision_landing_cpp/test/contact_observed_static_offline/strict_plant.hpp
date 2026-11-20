// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_actual_contact_offline/contact_continuation.hpp"
#include "aruco_precision_landing_cpp/contact_uncertainty_tightening.hpp"
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/** @brief 同一锁下的实际物理状态和采用身份；time/cache_time为原绝对模型秒。 */
struct StrictSnapshot
{
  TerminalNominalState state;
  TerminalNominalControl cache,old;
  double time{1000.},cache_time{999.996};
  std::uint64_t adopted{1};
  std::string producer{"POSITION"};
  bool stopped{false};
  std::string failure;
  Eigen::Vector3d omega{Eigen::Vector3d::Zero()};
  double wall_time{1000.},physics_lag_s{0.};
};
/** @brief 请求执行球：NED COM位置/速度、FRD到NED姿态及FRD实际角速度中心。 */
struct StrictExecutionBall
{
  TerminalNominalState state;
  Eigen::Vector3d omega;
  ContactRigidBodyErrorBounds radius;
  /** @brief 可选精确计划锚点；null保留原TERM行为，有值时须在原子采用边界核对。 */
  std::optional<double> exact_anchor_time;
};
/** @brief 实际采用事务结果；拒绝不改cache，actual仍包含真实推进后的状态。 */
struct StrictCommitResult
{
  bool accepted{false};
  std::string reason;
  StrictSnapshot actual;
  double gate_wall_time{1000.};
};

/**
 * @brief 原Trace的独立墙钟物理推进封装；所有状态/日志访问由单一互斥锁串行化。
 * @details start前不积分；启动后即使Source/NMPC阻塞仍按原<=1ms步长追赶steady_clock。
 * 不改变原模型/接触/evaluator，不证明实时、连续驻留或任务通过。
 */
class StrictPlant
{
public:
  /**
   * @brief 绑定原Trace与完全相同的初态/控制身份，不启动线程或推进状态。
   * @param trace 必须比本对象长寿；其初态须与initial.state逐位相同，运行时禁止外部step。
   * @param initial 原1000秒状态、实际cache/old/cache_time/adoption；model为原冻结模型。
   * @param end 原绝对停止秒，生产为1030；局部线程测试可使用更短时域。
   * @throws invalid_argument 非法模型、初态、时钟或控制；分配异常沿标准库上抛。
   */
  StrictPlant(actual_contact::Trace & trace,StrictSnapshot initial,
    const TerminalNominalParameters & model,double end=1030.)
  :trace_(trace),current_(std::move(initial)),end_(end)
  {
    if(current_.time!=1000. || !std::isfinite(end_) || end_<=1000. || end_>1030. ||
      current_.stopped || !current_.failure.empty() || !std::isfinite(current_.cache_time) ||
      current_.cache_time>current_.time || current_.producer.empty() || current_.adopted==0 ||
      !TerminalNominalModel::validate_parameters(model) ||
      !TerminalNominalModel::validate_state(current_.state) ||
      !boxed(current_.cache) || !boxed(current_.old))
    {throw std::invalid_argument("invalid strict plant initial state");}
    current_.omega=trace_.measured_omega();history_.reserve(601);history_.push_back(current_);
  }
  ~StrictPlant() {stop();}
  StrictPlant(const StrictPlant &)=delete;
  StrictPlant & operator=(const StrictPlant &)=delete;

  /** @brief 记录唯一steady原点并启动物理线程；重复/停止后启动抛logic_error，线程失败封存。 */
  void start()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(started_ || current_.stopped) {throw std::logic_error("strict plant already started/stopped");}
    started_=true;origin_=Clock::now();
    try {worker_=std::thread([this] {run();});}
    catch(const std::exception & e) {fail(e.what());throw;}
  }
  /**
   * @brief 返回精确1000+n*.05网格的实际历史状态，不外推或用晚到状态覆盖历史。
   * @throws invalid_argument 非原网格/任务外时刻；runtime_error 尚未达到且物理已停止。
   */
  StrictSnapshot sample(double time)
  {
    if(!std::isfinite(time) || time<1000. || time>1030.)
    {throw std::invalid_argument("strict sample time outside task");}
    const auto index=std::llround((time-1000.)/.05);
    if(time!=1000.+static_cast<double>(index)*.05)
    {throw std::invalid_argument("strict sample requires original 50ms grid");}
    if(!wait_until(time)) {throw std::runtime_error("strict sample not physically reached");}
    std::lock_guard<std::mutex> lock(mutex_);
    if(static_cast<std::size_t>(index)>=history_.size())
    {throw std::runtime_error("strict sample history missing");}
    return history_[index];
  }
  /** @brief 先按当前墙钟应用实际cache，再返回完整一致副本；线程/Trace异常封存到failure。 */
  StrictSnapshot snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);advance_wall_safely();mark_wall();return current_;
  }
  /** @brief 纯读取未截断的steady绝对模型秒；停止后的真实延迟仍增长，不推进或回填物理时间。 */
  double wall_time() const {std::lock_guard<std::mutex> lock(mutex_);return wall_now();}
  /** @brief 等待实际物理时刻达到time；停止/未启动/越界而尚未达到返回false，不自行跳时间。 */
  bool wait_until(double time)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if(!std::isfinite(time) || time<1000. || time>end_) {return false;}
    changed_.wait(lock,[&] {return current_.time>=time || current_.stopped || !started_;});
    return current_.time>=time;
  }
  /**
   * @brief 原候选的原子实际采用门；先真实推进，核旧身份、deadline、剩余hold及原box/slew。
   * @param requested 求解入口真正使用的snapshot；deadline/end为绝对结果截止/保持末端。
   * @param terminal TERMINAL必须提供原执行四球；当前实际状态/omega越界即拒绝。
   * 若含exact_anchor_time，还须在每次锁内核验与最终gate_wall精确匹配当前物理/墙钟时刻。
   * @return accepted只表示采用门通过；最终墙钟点缺少实际状态证明时明确拒绝，
   * 不重投影、不改cache/old/adoption、不将该拒绝记为Trace物理失败。
   */
  StrictCommitResult commit(const TerminalNominalControl & candidate,const StrictSnapshot & requested,
    double deadline,double end,const std::string & producer,
    const std::optional<StrictExecutionBall> & terminal=std::nullopt)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto reject=[&](const char * reason) {
        mark_wall();return StrictCommitResult{false,reason,current_,current_.wall_time};
      };
    const auto anchor_stale=[&](double wall) {
        if(!terminal || !terminal->exact_anchor_time) {return false;}
        const double anchor=*terminal->exact_anchor_time;
        return !std::isfinite(anchor) || requested.time!=anchor || current_.time!=anchor || wall!=anchor;
      };
    const auto limits=[&](double wall) -> const char * {
        if(!std::isfinite(deadline) || !std::isfinite(end) || !std::isfinite(requested.time) ||
          requested.time>current_.time || deadline<requested.time || deadline>end_ || end>end_ ||
          wall>deadline || wall>=end) {return "STRICT_COMMIT_DEADLINE";}
        const double hold=end-wall;
        if(hold>.05 || producer.empty() || !boxed(candidate)) {return "STRICT_COMMIT_CONTROL_LIMIT";}
        const Eigen::Vector4d delta=Eigen::Vector4d(3.,.15,.15,.15)*(hold/.05);
        if(((TerminalNominalModel::pack_control(candidate)-TerminalNominalModel::pack_control(current_.cache)).cwiseAbs().array()>delta.array()).any())
        {return "STRICT_COMMIT_CONTROL_LIMIT";}
        return nullptr;
      };
    // 验证本身和追赶积分也消耗墙钟；二次推进后重新核身份/执行球，不能沿用入口时间。
    for(int pass=0;pass<2;++pass) {
      advance_wall_safely();
      if(!started_ || current_.stopped) {return reject("STRICT_PLANT_STOPPED");}
      if(requested.adopted!=current_.adopted || requested.cache_time!=current_.cache_time ||
        requested.producer!=current_.producer || !same(requested.cache,current_.cache) ||
        !same(requested.old,current_.old)) {return reject("STRICT_COMMIT_PREVIOUS_IDENTITY");}
      // 点时刻计划不能凭仍在空间球内就跨时采用；检查与追赶积分同在实际采用锁下。
      if(anchor_stale(wall_now())) {return reject("STRICT_COMMIT_PLAN_ANCHOR_STALE");}
      if(const char * reason=limits(wall_now())) {return reject(reason);}
      if((producer=="TERMINAL" && !terminal) || (terminal && !inside(*terminal)))
      {return reject("STRICT_COMMIT_EXECUTION_BALL");}
    }
    const double gate_wall=wall_now();
    if(anchor_stale(gate_wall)) {return reject("STRICT_COMMIT_PLAN_ANCHOR_STALE");}
    if(const char * reason=limits(gate_wall)) {return reject(reason);}
    // 追赶积分及验证仍消耗真实时间。尚未证明墙钟采用点的状态时，不能把新cache
    // 回填到较早的物理cursor；保留旧命令并如实封存资格不足，而不是伪造零lag。
    if(current_.time<gate_wall) {return reject("STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL");}
    current_.old=current_.cache;current_.cache=candidate;current_.cache_time=current_.time;
    ++current_.adopted;current_.producer=producer;++hold_stage_;
    mark_wall();return {true,"STRICT_COMMIT_ACCEPTED",current_,gate_wall};
  }
  /**
   * @brief 原Tc首次绑定并收紧物理末端至min(原末端,Tc+1)；相同Tc不变，更改由原Trace拒绝。
   * @throws runtime_error 非法/更改Tc；已经真实越过末端时保存失败和实际停止点，不回写状态。
   */
  void capture(double time)
  {
    std::lock_guard<std::mutex> lock(mutex_);advance_wall_safely();
    try {trace_.capture(time);}
    catch(const std::exception & e) {fail(e.what());throw;}
    if(!capture_) {
      capture_=time;end_=std::min(end_,time+1.);
      if(current_.time>end_) {fail("STRICT_CAPTURE_END_ALREADY_PASSED");}
      else if(current_.time==end_) {current_.stopped=true;}
      changed_.notify_all();
    }
  }
  /** @brief 停止前追赶调用时的实际墙钟，随后join线程；不重置状态/cache或吞掉已保存失败。 */
  void stop()
  {
    {std::lock_guard<std::mutex> lock(mutex_);advance_wall_safely();current_.stopped=true;changed_.notify_all();}
    if(worker_.joinable()) {worker_.join();}
  }
  /** @brief 停止后保存原Trace终结事实；返回原采样接触接受值，不是连续/strict/任务资格。 */
  bool finish(const std::string & reason,int commands)
  {
    stop();std::lock_guard<std::mutex> lock(mutex_);return trace_.finish(current_.time,reason,commands);
  }
  /** @brief 锁保护的真实首触历史标记；不供控制器反馈或授予接触成功。 */
  bool contacted() const {std::lock_guard<std::mutex> lock(mutex_);return trace_.contacted();}
  /** @brief 锁保护的原实际FRD角速度副本；触后保持真实servo状态，不能用指令覆盖。 */
  Eigen::Vector3d omega() const {std::lock_guard<std::mutex> lock(mutex_);return trace_.measured_omega();}

private:
  using Clock=std::chrono::steady_clock;
  static bool same(const TerminalNominalControl & a,const TerminalNominalControl & b)
  {return TerminalNominalModel::pack_control(a)==TerminalNominalModel::pack_control(b);}
  static bool boxed(const TerminalNominalControl & u)
  {
    const auto v=TerminalNominalModel::pack_control(u);
    return v.allFinite() && v[0]>=0. && v[0]<=30. && v.tail<3>().cwiseAbs().maxCoeff()<=1.5;
  }
  bool inside(const StrictExecutionBall & ball) const
  {
    const auto & r=ball.radius;
    const std::array<double,4> radii{r.position_m,r.velocity_mps,r.orientation_rad,r.angular_velocity_radps};
    return TerminalNominalModel::validate_state(ball.state) && ball.omega.allFinite() &&
      std::all_of(radii.begin(),radii.end(),[](double x) {return std::isfinite(x)&&x>=0.;}) &&
      (current_.state.position_com_ned_m-ball.state.position_com_ned_m).norm()<=r.position_m &&
      (current_.state.velocity_com_ned_mps-ball.state.velocity_com_ned_mps).norm()<=r.velocity_mps &&
      current_.state.orientation_body_frd_to_ned.angularDistance(ball.state.orientation_body_frd_to_ned)<=r.orientation_rad &&
      (current_.omega-ball.omega).norm()<=r.angular_velocity_radps;
  }
  void fail(const std::string & reason)
  {
    // 原Trace在未触地trial前先采用ideal rate；失败快照也保留这次实际omega变化。
    current_.omega=trace_.measured_omega();
    if(current_.failure.empty()) {current_.failure=reason;}current_.stopped=true;changed_.notify_all();
  }
  double wall_now() const
  {return started_?1000.+std::chrono::duration<double>(Clock::now()-origin_).count():1000.;}
  void mark_wall() {current_.wall_time=wall_now();current_.physics_lag_s=current_.wall_time-current_.time;}
  void advance_wall_safely()
  {
    if(!started_ || current_.stopped) {return;}
    try {advance(std::min(end_,wall_now()));}
    catch(const std::exception & e) {fail(e.what());}
    catch(...) {fail("STRICT_PLANT_UNKNOWN_EXCEPTION");}
  }
  void advance(double target)
  {
    while(current_.time<target && !current_.stopped) {
      const double grid=1000.+static_cast<double>(next_grid_)*.05;
      const double dt=std::min({.001,target-current_.time,grid-current_.time});
      if(!(dt>0.)) {throw std::runtime_error("strict physics clock stalled");}
      PostcaptureStep step;
      if(!trace_.step(current_.state,current_.cache,current_.old,current_.time,dt,
        current_.adopted,current_.cache_time,current_.producer,hold_stage_,&step))
      {fail(step.failure.empty()?"STRICT_PHYSICS_STEP_REJECTED":step.failure);break;}
      current_.state=step.next.physical;current_.omega=trace_.measured_omega();current_.time+=dt;
      if(current_.time>=end_) {current_.stopped=true;}
      if(current_.time==grid) {
        // 原advance在实际hold末端令old=cache；跨边界的旧求解身份不能继续采用。
        current_.old=current_.cache;mark_wall();history_.push_back(current_);++next_grid_;
      }
    }
    changed_.notify_all();
  }
  void run()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    while(!current_.stopped) {
      advance_wall_safely();
      if(!current_.stopped) {
        const auto wake=origin_+std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(current_.time-1000.+.001));
        changed_.wait_until(lock,wake);
      }
    }
  }
  actual_contact::Trace & trace_;StrictSnapshot current_;
  double end_;std::optional<double> capture_;std::uint64_t hold_stage_{0};
  int next_grid_{1};bool started_{false};Clock::time_point origin_;
  mutable std::mutex mutex_;std::condition_variable changed_;std::thread worker_;
  std::vector<StrictSnapshot> history_;
};
}  // namespace aruco_precision_landing_cpp::observed_static_offline
