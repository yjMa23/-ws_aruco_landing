// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <fstream>
#include <iomanip>
#include <filesystem>
#include <chrono>
#include "../contact_actual_period_recording_offline/precision_array_writer.hpp"
#include "../contact_actual_period_recording_offline/thread_cost.hpp"
#include "../contact_slew_recovery_offline/slew_recovery_control.hpp"
#include "../contact_postcapture_offline/contact_postcapture_evaluator.hpp"

namespace aruco_precision_landing_cpp::actual_contact
{
/**
 * @brief 零时间误差原Tc的采样接受条件；窗口外首触即使已驻留仍须拒绝。
 * @param capture 原COMMIT时刻秒；first为actual首触，settled为原采样驻留确认时刻。
 * @return 三时刻有限非负、首触精确等于Tc且驻留不早于首触时true。
 * @note 缺失/负值/非有限均拒绝；无副作用，不证明步内连续驻留或真实着陆。
 */
inline bool sampled_original_window_accepted(
  const std::optional<double> & capture,double first,double settled)
{
  return capture && std::isfinite(*capture) && *capture>=0. &&
         std::isfinite(first) && first>=0. && first==*capture &&
         std::isfinite(settled) && settled>=first;
}
/**
 * @brief POSITION实际采用边界，经原dt缩放governor及严格浮点向内校验。
 * @param previous 实际旧cache，requested为不修改的原请求，hold_s为(0,.05]秒。
 * @param position_confirmed 原独立POSITION反馈已确认，未确认无输出。
 * @return 原box/slew内的请求投影；非法参数或cache返回nullopt，无副作用。
 */
inline std::optional<TerminalNominalControl> bounded_actual_position_control(
  const TerminalNominalControl & previous,const TerminalNominalControl & requested,
  double hold_s,bool position_confirmed)
{
  const auto governed=slew_recovery_control(previous,requested,hold_s,position_confirmed);
  if(!governed){return std::nullopt;}
  const auto a=TerminalNominalModel::pack_control(previous);
  auto b=TerminalNominalModel::pack_control(*governed);
  const Eigen::Vector4d delta=Eigen::Vector4d(3.,.15,.15,.15)*(hold_s/.05);
  for(int j=0;j<4;++j){
    // 有限精度的old±delta再减old可能向外一ulp；只向旧命令收紧，不放宽原比较。
    if(std::abs(b[j]-a[j])>delta[j]){b[j]=std::nextafter(b[j],a[j]);}
    if(std::abs(b[j]-a[j])>delta[j]){return std::nullopt;}
  }
  return TerminalNominalControl{b[0],b.tail<3>()};
}
/** @brief 固定offline mg−.1N/零rate参考；仅使用原model和actual previous，无GT或接触反馈。 */
inline std::optional<TerminalNominalControl> force_bias_control(
  const TerminalNominalControl & previous,const TerminalNominalParameters & model,
  double hold_s,bool position_confirmed)
{
  if(!TerminalNominalModel::validate_parameters(model)||model.mass_kg*model.gravity_mps2<=.1)
  {return std::nullopt;}
  return bounded_actual_position_control(previous,{model.mass_kg*model.gravity_mps2-.1,Eigen::Vector3d::Zero()},hold_s,position_confirmed);
}
/**
 * @brief 静态水平offline接触续控请求；按相对中心gap/速度临界阻尼，不读接触评价。
 * @param measured 当前显式离线COM测量，omega为当前IMU角速度；deck为同刻预测均值。
 * @param model 原质量/接触臂几何；frequency_radps为事前固定频率，默认原8rad/s，预载仍.1N。
 * @return 未限幅原请求；非法/动态/非水平mean、推力方向不安全或非正请求返回nullopt。
 * @note 无状态、异常或采用副作用；调用者仍必须执行原POSITION box/slew门。
 */
inline std::optional<TerminalNominalControl> normal_feedback_request(
  const TerminalNominalState & measured,const Eigen::Vector3d & omega,
  const TerminalDeckNode & deck,const TerminalNominalParameters & model,
  double frequency_radps=8.)
{
  if(!std::isfinite(frequency_radps)||frequency_radps<=0.||!TerminalNominalModel::validate_parameters(model)||!TerminalNominalModel::validate_state(measured)||
    !TerminalNominalModel::validate_deck_node(deck)||!omega.allFinite()||
    deck.velocity_ned_mps.squaredNorm()!=0.||deck.angular_velocity_deck_radps.squaredNorm()!=0.){return std::nullopt;}
  const Eigen::Matrix3d r=measured.orientation_body_frd_to_ned.toRotationMatrix();
  const Eigen::Matrix3d d=deck.orientation_deck_up_to_ned.toRotationMatrix();
  if((d.col(2)+Eigen::Vector3d::UnitZ()).squaredNorm()!=0.){return std::nullopt;}
  const double alignment=d.col(2).dot(r.col(2));if(alignment>=-.5){return std::nullopt;}
  const Eigen::Vector3d arm=model.r_bc_body_m-model.r_bg_body_m;
  const Eigen::Vector3d rho=d.transpose()*(measured.position_com_ned_m+r*arm-deck.position_ned_m);
  const Eigen::Vector3d velocity=d.transpose()*(measured.velocity_com_ned_mps+r*omega.cross(arm)-deck.velocity_ned_mps);
  const double thrust=model.mass_kg*(model.gravity_mps2*d(2,2)+frequency_radps*frequency_radps*rho.z()+2.*frequency_radps*velocity.z()+.1/model.mass_kg)/alignment;
  if(!std::isfinite(thrust)||thrust<=0.){return std::nullopt;}
  return TerminalNominalControl{thrust,Eigen::Vector3d::Zero()};
}
template<class V> void array(std::ostream & out,const V & v)
{if(actual_period_recording::write_precision17_array(out,v)){return;}out << '[';for (int k=0;k<static_cast<int>(v.size());++k){if(k){out << ',';}out << v[k];}out << ']';}
inline void four(std::ostream & out,const std::array<Eigen::Vector3d,4> & v)
{out << '[';for(int k=0;k<4;++k){if(k){out << ',';}array(out,v[k]);}out << ']';}
inline void evaluation(std::ostream & out,const PostcaptureEvaluation & e)
{
  out << "{\"rho\":";four(out,e.rho);out << ",\"vrel\":";four(out,e.relative_velocity);
  out << ",\"forces\":";four(out,e.force_ned);out << ",\"fn\":";array(out,e.normal_force_n);
  out << ",\"derivative\":";array(out,e.derivative);out << ",\"power\":";array(out,e.integral_rate);
  out << ",\"path\":";array(out,e.original.path_margins);out << ",\"terminal\":";array(out,e.original.terminal_margins);
  out << ",\"eR\":";array(out,e.original.attitude_error_rad);out << ",\"ew\":";array(out,e.original.angular_rate_error_deck_radps);
  out << ",\"proxy\":";array(out,std::array<double,3>{e.original.smooth_impulse_ns,e.original.smooth_energy_j,e.original.smooth_separating_speed_mps});
  out << ",\"energy\":" << e.energy_j << '}';
}

/**
 * @brief 单一实际连续执行状态及接触证据；GT motion仅传给独立evaluator，不输出控制反馈。
 * @details common x仅为本状态的逐位镜像，step入口严格核对，禁止从外部终态重置。
 */
class Trace
{
public:
  /** @brief 从原任务初态创建证据流；记录事前固定频率（默认原8rad/s）与两种独立续控策略标记（均默认false，不能同时true，仅记录证据）；非法频率/已有路径/I/O错误抛异常，无控制/plant推进。 */
  Trace(const std::string & name,const TerminalNominalState & initial,
    const TerminalNominalParameters & model,const TerminalSyntheticDeckParameters & motion,
    std::uint64_t epoch,const TerminalNominalControl & initial_control,
    const TerminalNominalControl & initial_previous,double initial_cache_time,
    std::uint64_t initial_adoption,double normal_frequency_radps=8.,
    bool geometric_preload=false,bool normal_slew_mpc=false):model_(model),motion_(motion),epoch_(epoch)
  {
    if(!std::isfinite(normal_frequency_radps)||normal_frequency_radps<=0.){throw std::runtime_error("invalid contact frequency");}
    if(geometric_preload&&normal_slew_mpc){throw std::runtime_error("ambiguous contact policy");}
    state_.physical=initial;
    state_.omega_body_radps=initial_control.body_rate_sp_frd_radps;
    const auto open=[](const std::string & path){
      if(std::filesystem::exists(path)){throw std::runtime_error("contact evidence exists");}
      std::ofstream f(path);f.exceptions(std::ios::badbit|std::ios::failbit);f << std::setprecision(17);return f;
    };
    steps_=open(name+"_contact_steps.jsonl");summary_=open(name+"_contact_summary.json");
    dwell_points_=open(name+"_dwell_points.csv");dwell_points_ << "time_s,quiet\n";record_dwell_point(0.,false);
    auto input=open(name+"_contact_input.json");input << "{\"initial\":";array(input,ContactPostcaptureEvaluator::pack(state_));
    input << ",\"initial_control\":";array(input,TerminalNominalModel::pack_control(initial_control));
    input << ",\"initial_previous\":";array(input,TerminalNominalModel::pack_control(initial_previous));
    input << ",\"initial_cache_time\":" << initial_cache_time << ",\"initial_adoption\":" << initial_adoption;
    input << ",\"physical\":";array(input,TerminalNominalModel::pack_parameters(model_));
    input << ",\"contact\":";array(input,std::array<double,5>{contact_.stiffness_npm,contact_.damping_ns_pm,contact_.friction,contact_.tangent_epsilon_mps,contact_.rate_time_constant_s});
    input << ",\"motion\":{\"mode\":" << int(motion_.motion) << ",\"origin\":";array(input,motion_.origin_ned_m);
    input << ",\"translation\":";array(input,motion_.translation_velocity_ned_mps);
    input << ",\"heave\":";array(input,std::array<double,3>{motion_.heave_amplitude_m,motion_.heave_angular_frequency_radps,motion_.heave_phase_rad});
    input << ",\"roll\":";array(input,std::array<double,3>{motion_.roll_amplitude_rad,motion_.roll_angular_frequency_radps,motion_.roll_phase_rad});
    input << ",\"pitch\":";array(input,std::array<double,3>{motion_.pitch_amplitude_rad,motion_.pitch_angular_frequency_radps,motion_.pitch_phase_rad});
    input << "},\"epoch\":" << epoch_ << ",\"time_origin\":1000,\"macro_dt\":0.001,\"force_bias_n\":0.1,\"continuation_s\":1,\"continuation_policy\":" << std::quoted(normal_slew_mpc?"NORMAL_REACHABLE_SLEW_MPC":geometric_preload?"GEOMETRIC_PRELOAD_CONTINUATION":"STATIC_NORMAL_FEEDBACK") << ",\"normal_frequency_radps\":";
    if(normal_slew_mpc){input << "null,\"normal_target_rule\":\"FIRST_EXPLICIT_SLEW_WITNESS_IN_FROZEN_WINDOW\",\"normal_terminal_velocity_mps\":-0.005";}
    else{input << normal_frequency_radps;}
    input << ",\"landing_success\":null}\n";
  }
  /** @brief 记录原真实COMMIT的固定Tc；不允许事后变更或延长，非法时抛runtime_error。 */
  void capture(double time)
  {if(!std::isfinite(time)||(capture_ && *capture_!=time)){throw std::runtime_error("capture Tc changed");}capture_=time;}
  /**
   * @brief 将当前真正采用cache施加到唯一连续状态，并保存完整物理/evaluator原值。
   * @param mirror 原common实际x镜像，必须与上一步逐位相同；u/old来自真实ADOPT。
   * @param time 绝对synthetic秒，dt≤.001；adoption/cache_time/producer为实际采用身份。
   * @return 成功写step并推进内部状态；失败写trial、不推进。无控制输出。
   * @note 首触前仅按原ideal-rate采用u_rate；一旦触过，即使反弹也不覆盖实际omega。
   */
  bool step(const TerminalNominalState & mirror,const TerminalNominalControl & u,
    const TerminalNominalControl & old,double time,double dt,std::uint64_t adoption,
    double cache_time,const std::string & producer,std::uint64_t hold_stage,PostcaptureStep * out)
  {
    if (TerminalNominalModel::pack_state(mirror)!=TerminalNominalModel::pack_state(state_.physical))
    {throw std::runtime_error("actual contact state mirror reset");}
    const auto before_rate_adoption=state_;
    Eigen::Vector3d jump=Eigen::Vector3d::Zero();double jump_work=0.;
    if(!state_.contacted){
      // 原ideal-rate的新采用是瞬时servo冲量；触后绝不以指令重置实际omega。
      const auto a=state_.omega_body_radps,b=u.body_rate_sp_frd_radps;
      jump=state_.physical.orientation_body_frd_to_ned*(model_.inertia_com_body_kgm2*(b-a));
      jump_work=.5*(b.dot(model_.inertia_com_body_kgm2*b)-a.dot(model_.inertia_com_body_kgm2*a));
      state_.omega_body_radps=b;
    }
    const PostcaptureCacheIdentity identity{epoch_,epoch_,adoption,producer,cache_time,cache_time,time};
    if(!ContactPostcaptureEvaluator::valid_identity(identity)){throw std::runtime_error("actual cache identity invalid");}
    PostcaptureStep next;
    const bool ok=ContactPostcaptureEvaluator::step(state_,u,old,model_,contact_,motion_,time-1000.,dt,&next);
    steps_ << "{\"a\":" << time << ",\"b\":" << time+dt << ",\"hold_stage\":" << hold_stage << ",\"adoption\":" << adoption << ",\"cache_time\":" << cache_time
      << ",\"producer\":" << std::quoted(producer) << ",\"before_rate_adoption\":";array(steps_,ContactPostcaptureEvaluator::pack(before_rate_adoption));
    steps_ << ",\"ideal_jump_impulse\":";array(steps_,jump);steps_ << ",\"ideal_jump_work\":" << jump_work << ",\"x\":";array(steps_,ContactPostcaptureEvaluator::pack(state_));
    steps_ << ",\"u\":";array(steps_,TerminalNominalModel::pack_control(u));steps_ << ",\"old\":";array(steps_,TerminalNominalModel::pack_control(old));
    steps_ << ",\"ok\":" << ok << ",\"failure\":" << std::quoted(next.failure) << ",\"next\":";array(steps_,ContactPostcaptureEvaluator::pack(next.next));
    steps_ << ",\"pre_contacted\":" << state_.contacted << ",\"next_contacted\":" << next.next.contacted
      << ",\"first\":" << next.first_contact << ",\"event_time\":" << next.event_time_s << ",\"event_foot\":" << next.event_foot << ",\"event_x\":";
    array(steps_,ContactPostcaptureEvaluator::pack(next.event_state));steps_ << ",\"pre_dt\":" << next.precontact_duration_s << ",\"exact_error\":" << next.exact_error
      << ",\"post_dt\":";array(steps_,next.post_dt);steps_ << ",\"internal_rejected\":" << next.internal_rejected << ",\"max_local_ratio\":" << next.max_local_ratio;
    if(!ok){steps_ << "}\n";*out=next;return false;}
    const auto contact_seconds=ContactPostcaptureEvaluator::sampled_contact_duration_s(next,dt);
    if(!contact_seconds){throw std::runtime_error("invalid contact time split");}
    PostcaptureEvaluation e;
    if(!ContactPostcaptureEvaluator::evaluate(next.next,u,old,model_,contact_,motion_,time+dt-1000.,&e))
    {throw std::runtime_error("actual contact metric rejected");}
    steps_ << ",\"integral\":";array(steps_,next.integrals);steps_ << ",\"eval\":";evaluation(steps_,e);steps_ << "}\n";
    integral_+=next.integrals;ideal_jump_+=jump;ideal_work_+=jump_work;if(next.first_contact){first_=1000.+next.event_time_s;}
    const auto quiet_sample=ContactPostcaptureEvaluator::sampled_quiet(next.next.contacted,e,model_);
    const bool quiet=quiet_sample.value_or(false);
    double min_gap=INFINITY,max_normal=-INFINITY;
    for(int j=0;j<4;++j){const auto & p=e.rho[j];const auto & v=e.relative_velocity[j];
      min_gap=std::min(min_gap,p.z());max_normal=std::max(max_normal,v.z());}
    if(next.next.contacted && e.normal_force_n.sum()==0. && min_gap>1e-7 && max_normal>0.){rebound_=true;}
    dwell_=quiet?dwell_+*contact_seconds:0.;if(settled_at_<0. && dwell_>=.10-1e-12){settled_at_=time+dt;}
    if(next.dwell_points.empty()){record_dwell_point(time+dt-1000.,quiet_sample);}
    else{for(const auto & point:next.dwell_points){record_dwell_point(point.time_s,point.quiet);}}
    state_=next.next;*out=next;++count_;return true;
  }
  /** @brief 保存物理事实；只接受原Tc内首触且采样驻留成立，非连续证书，landing_success恒null。 */
  bool finish(double time,const std::string & stop,int new_commands)
  {
    const bool accepted=sampled_original_window_accepted(capture_,first_,settled_at_);
    summary_ << "{\"end_time\":" << time << ",\"stop\":" << std::quoted(stop) << ",\"actual_steps\":" << count_
      << ",\"capture_Tc\":" << (capture_?*capture_:-1.) << ",\"first_contact\":" << first_
      << ",\"original_window_inside\":" << (capture_&&first_==*capture_) << ",\"rebound\":" << rebound_
      << ",\"settled\":" << (settled_at_>=0.) << ",\"settled_at\":" << settled_at_ << ",\"continuation_commands\":" << new_commands
      << ",\"sampled_contact_acceptance\":" << accepted << ",\"continuous_dwell_qualified\":false"
      << ",\"final\":";array(summary_,ContactPostcaptureEvaluator::pack(state_));summary_ << ",\"integral\":";array(summary_,integral_);
    summary_ << ",\"ideal_jump_impulse\":";array(summary_,ideal_jump_);summary_ << ",\"ideal_jump_work\":" << ideal_work_;
    const auto upper=dwell_evidence_.upper_bound_s(time-1000.);
    summary_ << ",\"continuous_dwell_upper_s\":";if(upper){summary_ << *upper;}else{summary_ << "null";}
    summary_ << ",\"continuous_dwell_excluded\":" << (upper && *upper<.10);
    summary_ << ",\"landing_success\":null,\"real_contact\":false,\"runtime_qualified\":false}\n";
    return accepted;
  }
  bool contacted() const {return state_.contacted;}
  /** @brief 当前显式离线IMU量；仅返回omega，不暴露Fn或接触/成功反馈。 */
  const Eigen::Vector3d & measured_omega() const {return state_.omega_body_radps;}
private:
  PostcaptureState state_;TerminalNominalParameters model_;TerminalSyntheticDeckParameters motion_;
  void record_dwell_point(double time,std::optional<bool> quiet)
  {dwell_evidence_.observe(time,quiet);dwell_points_ << time << "," << (quiet?int(*quiet):-1) << "\n";}
  PostcaptureDwellExclusion dwell_evidence_{0.};
  PostcaptureParameters contact_;std::uint64_t epoch_;std::ofstream steps_,summary_,dwell_points_;
  std::optional<double> capture_;double first_{-1.},dwell_{0.},settled_at_{-1.};bool rebound_{false};int count_{0};
  Eigen::Vector3d ideal_jump_{Eigen::Vector3d::Zero()};double ideal_work_{0.};
  Eigen::Matrix<double,13,1> integral_{Eigen::Matrix<double,13,1>::Zero()};
};
/** @brief 原whole_s墙钟采样点保持，另记包含新增采样/CSV的through_cost_record_s；I/O失败传播，无控制副作用。 */
class PeriodTiming
{
public:
  PeriodTiming(std::ostream & out,std::chrono::steady_clock::time_point begin,int cycle,
    double now,const bool & continuation,const Trace & trace)
  :out_(out),begin_(begin),cycle_(cycle),now_(now),continuation_(continuation),trace_(trace),thread_begin_(actual_period_recording::sample_thread_cost()){}
  ~PeriodTiming() noexcept(false)
  {out_ << cycle_ << ',' << now_ << ',';
    // 原前缀写出之后仍在同一点采wall；新增CPU末样本稍后，不能替代或收紧原whole_s。
    const auto wall_end=std::chrono::steady_clock::now();const auto thread_end=actual_period_recording::sample_thread_cost();
    out_ << std::chrono::duration<double>(wall_end-begin_).count() << ',' << continuation_ << ',' << trace_.contacted()
      << ',' << double(thread_end.cpu_ns-thread_begin_.cpu_ns)*1e-9
      << ',' << thread_end.voluntary-thread_begin_.voluntary << ',' << thread_end.involuntary-thread_begin_.involuntary
      << ',' << thread_end.minor_faults-thread_begin_.minor_faults << ',' << thread_end.major_faults-thread_begin_.major_faults
      << ',' << std::chrono::duration<double>(std::chrono::steady_clock::now()-begin_).count() << '\n';}
  PeriodTiming(const PeriodTiming &)=delete;
  PeriodTiming & operator=(const PeriodTiming &)=delete;
private:
  std::ostream & out_;std::chrono::steady_clock::time_point begin_;int cycle_;double now_;
  const bool & continuation_;const Trace & trace_;
  actual_period_recording::ThreadCost thread_begin_;
};
}  // namespace aruco_precision_landing_cpp::actual_contact
