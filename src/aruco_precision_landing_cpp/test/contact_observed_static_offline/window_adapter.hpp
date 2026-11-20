// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "sensor_source.hpp"
#include "aruco_precision_landing_cpp/contact_window_task.hpp"
#include "aruco_precision_landing_cpp/contact_observed_clock_grid.hpp"
#include <cstdlib>
#include <fstream>
#include <optional>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/** @brief legacy保持零年龄；certified仅由原完整receipt授权消费原H，不续期或更改Source。 */
enum class ConsumerProfile {kLegacyZeroAge,kCertifiedHorizon};

namespace receipt_detail
{
inline void need(bool value,const char * reason)
{if(!value) {throw std::runtime_error(reason);}}
inline Eigen::Vector3d vector(const Json & value)
{
  const auto v=value.get<std::array<double,3>>();
  return {v[0],v[1],v[2]};
}
inline Json vector(const Eigen::Vector3d & value)
{return {value.x(),value.y(),value.z()};}
inline std::string quote(const std::string & value)
{
  std::string result="'";
  for(char c:value) {result+=c=='\''?"'\\''":std::string(1,c);}
  return result+"'";
}
/** @brief 完整packet逐字段身份；只用于绑定已验凭证，不代替来源数学验证。 */
inline Json identity(const ContactPredictionPacket & p)
{
  Json out={{"clock",int(p.clock)},{"frame",int(p.position_frame)},{"epoch",p.epoch},{"sequence",p.sequence},
    {"observation",p.observation_time_s},{"origin",p.origin_time_s},{"publish",p.publish_time_s},
    {"receive",p.receive_time_s},{"observation_age",p.maximum_observation_age_s},
    {"transport_age",p.maximum_transport_age_s},{"artifact_id",p.artifact_id},{"artifact_sha256",p.artifact_sha256},
    {"domain",int(p.simulation_domain)},{"qualification",p.simulation_qualification_sha256},
    {"derived_proof",p.simulation_derived_proof_sha256},{"valid",p.prediction_valid},{"tail",p.tail_or_ood},
    {"motion",{p.deck_motion.speed_mps,p.deck_motion.acceleration_mps2,p.deck_motion.angular_speed_radps,
      p.deck_motion.angular_acceleration_radps2}},{"points",Json::array()},{"channels",Json::array()},
    {"frozen",{vector(p.frozen_origin.position_body_origin_ned_m),p.frozen_origin.position_error_m,
      p.frozen_origin.sample_time_s,p.frozen_origin.epoch,int(p.frozen_origin.clock),p.frozen_origin.valid}}};
  for(const auto & c:p.channels) {out["channels"].push_back({int(c.scope),c.trusted_horizon_s});}
  for(const auto & point:p.points) {
    const auto & m=point.mean;const auto & e=point.error;const auto & q=m.orientation_deck_to_ned;
    out["points"].push_back({m.relative_time_s,vector(m.position_ned_m),vector(m.velocity_ned_mps),
      vector(m.acceleration_ned_mps2),{q.w(),q.x(),q.y(),q.z()},vector(m.angular_velocity_ned_radps),
      vector(m.angular_acceleration_ned_radps2),{e.position_ned_m,e.velocity_ned_mps,e.orientation_rad,
      e.angular_velocity_ned_radps},point.required_channels});
  }
  return out;
}
/** @brief 精确绑定原连续六轴模型与同次完整证明；201个rounded节点不能替代此身份。 */
inline Json continuous_identity(const Json & receipt)
{
  Json out;
  for(const char * key:{"epoch","sequence","origin_s","observation_time_s","world_mean_pva",
      "proof_prefix_sha256","artifact_sha256"}) {out[key]=receipt.at(key);}
  return out;
}
}

/** @brief 绑定真实释放/接收时刻，保留观测、origin、全部集合及原age上限；非法时钟原子拒绝。 */
inline void apply_delivery(ContactPredictionPacket & packet,const Json & delivery)
{
  const double publish=delivery.at("publish_time_s"),receive=delivery.at("receive_time_s");
  receipt_detail::need(std::isfinite(publish)&&std::isfinite(receive)&&
    publish>=packet.origin_time_s&&receive>=publish,"SOURCE_DELIVERY_CLOCK_INVALID");
  packet.publish_time_s=publish;packet.receive_time_s=receive;
}

/**
 * @brief 逐字段转录独立读者已验证的201节点及四球，不重算或缩小数学集合。
 * @param receipt 本次reader成功退出后产生的限定exact-odometry、模型时钟凭证。
 * @return 明确离线bounded packet；缺失/非法字段抛异常，无控制或plant副作用。
 * @note raw observation序号从0开始，guard packet序号明确映射为tick+1。
 */
inline ContactPredictionPacket packet_from_receipt(const Json & receipt,
  ConsumerProfile profile=ConsumerProfile::kLegacyZeroAge)
{
  using receipt_detail::need;
  need(receipt.at("verified").get<bool>()&&receipt.at("deterministic_source_verified").get<bool>(),
    "SOURCE_RECEIPT_NOT_VERIFIED");
  need(!receipt.at("source_gate_pass").get<bool>()&&!receipt.at("qualified_adoption").get<bool>()&&
    !receipt.at("runtime_qualified").get<bool>()&&!receipt.at("full_offline_goal_pass").get<bool>(),
    "SOURCE_RECEIPT_QUALIFICATION_MISMATCH");
  ContactPredictionPacket p;p.clock=ContactPredictionClock::kSynthetic;
  p.position_frame=ContactPredictionFrame::kLocalNed;p.epoch=receipt.at("epoch");
  const auto tick=receipt.at("sequence").get<std::uint64_t>();
  need(p.epoch>0&&tick<=600,"SOURCE_RECEIPT_IDENTITY");
  p.sequence=tick+1;
  p.observation_time_s=receipt.at("observation_time_s");p.origin_time_s=receipt.at("origin_s");
  need(p.observation_time_s==p.origin_time_s,"SOURCE_RECEIPT_NOT_CURRENT");
  p.publish_time_s=p.receive_time_s=p.origin_time_s;
  p.maximum_observation_age_s=p.maximum_transport_age_s=0.;
  p.artifact_id="OFFLINE_OBSERVED_BOUNDED_CURRENT_P:"+std::to_string(p.epoch)+":"+std::to_string(tick);
  p.artifact_sha256=receipt.at("artifact_sha256");
  need(p.artifact_sha256.size()==64&&p.artifact_sha256.find_first_not_of("0123456789abcdef")==std::string::npos,
    "SOURCE_RECEIPT_ARTIFACT_IDENTITY");
  p.simulation_domain=ContactPredictionDomain::kCanonicalSimulationExactOdometry;
  const auto & motion=receipt.at("deck_motion");
  p.deck_motion={motion.at("speed_mps"),motion.at("acceleration_mps2"),
    motion.at("angular_speed_radps"),motion.at("angular_acceleration_radps2")};
  const double horizon=receipt.at("trusted_horizon_s");
  need(std::isfinite(horizon)&&horizon>0.&&horizon<=1.,"SOURCE_RECEIPT_HORIZON");
  need(profile==ConsumerProfile::kLegacyZeroAge||profile==ConsumerProfile::kCertifiedHorizon,
    "SOURCE_CONSUMER_PROFILE_INVALID");
  if(profile==ConsumerProfile::kCertifiedHorizon) {
    p.maximum_transport_age_s=p.maximum_observation_age_s=horizon;
  }
  for(auto & channel:p.channels) {channel={ContactPredictionScope::kOfflineBoundedContinuous,horizon};}
  const auto & forecast=receipt.at("forecast");need(forecast.size()==201,"SOURCE_RECEIPT_NODE_COUNT");
  for(std::size_t index=0;index<forecast.size();++index) {
    const auto & row=forecast.at(index);ContactPredictionPoint point;auto & mean=point.mean;
    mean.relative_time_s=row.at("tau");need(mean.relative_time_s==double(index)/200.,"SOURCE_RECEIPT_NODE_CLOCK");
    mean.position_ned_m=receipt_detail::vector(row.at("p"));mean.velocity_ned_mps=receipt_detail::vector(row.at("v"));
    mean.acceleration_ned_mps2=receipt_detail::vector(row.at("a"));
    const auto q=row.at("q_wxyz").get<std::array<double,4>>();
    mean.orientation_deck_to_ned={q[0],q[1],q[2],q[3]};
    mean.angular_velocity_ned_radps=receipt_detail::vector(row.at("omega_ned"));
    mean.angular_acceleration_ned_radps2=receipt_detail::vector(row.at("alpha_ned"));
    const auto error=row.at("balls").get<std::array<double,4>>();
    point.error={error[0],error[1],error[2],error[3]};point.required_channels=15;p.points.push_back(point);
  }
  p.prediction_valid=true;
  if(receipt.contains("runtime_delivery")) {apply_delivery(p,receipt.at("runtime_delivery"));}
  return p;
}

/**
 * @brief 真实运行独立源证明读者并持有当次不可变packet身份。
 * @details 每帧输出独占新文件；数学、来源或转录失配均无可消费缓存。哈希只作追溯。
 * @param epoch 原执行器会话身份；CPJ episode index到该时钟的映射由reader核对。
 * @throws invalid_argument epoch0；IO/子进程错误由verify返回具体失败，不产生命令。
 */
class ReceiptLoader
{
public:
  explicit ReceiptLoader(std::uint64_t epoch):state_(std::make_shared<State>())
  {if(epoch==0) {throw std::invalid_argument("invalid receipt runtime epoch");}state_->epoch=epoch;}
  std::uint64_t epoch() const {return state_->epoch;}
  /** @brief 调用可信reader验证本次完整前缀，只有其成功且字段绑定一致才返回verified=true。 */
  Json verify(const Json & frame)
  {
    state_->identity.reset();state_->continuous.reset();state_->derived.reset();
    const auto directory=std::filesystem::absolute(frame.at("journal_directory").get<std::string>());
    const auto output=directory/"receipt.json";const auto log=directory/"receipt_verifier.log";
    Json result={{"verified",false},{"reason","SOURCE_RECEIPT_REJECTED"},{"receipt_path",output.string()}};
    try {
      receipt_detail::need(frame.at("ready").get<bool>()&&!frame.at("failed").get<bool>(),"SOURCE_NOT_NUMERICALLY_READY");
      receipt_detail::need(!std::filesystem::exists(output)&&!std::filesystem::exists(log),"SOURCE_RECEIPT_ALREADY_EXISTS");
      const char * configured=std::getenv("CONTACT_OBSERVED_STATIC_SOURCE_VERIFIER");
      const auto script=configured?std::filesystem::path(configured):std::filesystem::path(__FILE__).parent_path()/"verify_source.py";
      receipt_detail::need(std::filesystem::is_regular_file(script),"SOURCE_RECEIPT_READER_MISSING");
      const std::string command="python3 -B "+receipt_detail::quote(script.string())+" --frame-directory "+
        receipt_detail::quote(directory.string())+" --output "+receipt_detail::quote(output.string())+
        " --runtime-epoch "+std::to_string(state_->epoch)+" > "+receipt_detail::quote(log.string())+" 2>&1";
      const int status=std::system(command.c_str());
      if(std::filesystem::is_regular_file(output)) {std::ifstream input(output);input>>result;}
      result["receipt_path"]=output.string();
      receipt_detail::need(status==0,"SOURCE_RECEIPT_READER_FAILED");
      receipt_detail::need(result.at("epoch")==state_->epoch&&result.at("sequence")==frame.at("tick")&&
        result.at("origin_s")==frame.at("origin"),"SOURCE_RECEIPT_FRAME_MISMATCH");
      const auto packet=packet_from_receipt(result);
      state_->continuous=receipt_detail::continuous_identity(result);
      state_->identity=receipt_detail::identity(packet);
      result["verified"]=true;
    } catch(const std::exception & error) {
      invalidate();
      const std::string detail=result.value("reason",std::string());
      result["verified"]=false;result["reason"]=detail.empty()?error.what():detail+": "+error.what();
    }
    return result;
  }
  /** @brief 将当前已验来源按实际wall映射时刻释放；不改磁盘数学凭证或重标观测年龄。 */
  Json release(Json receipt,double publish,double receive)
  {
    const auto previous=packet_from_receipt(receipt);
    receipt_detail::need(state_->identity&&receipt_detail::identity(previous)==*state_->identity,
      "SOURCE_RELEASE_NOT_CURRENT");
    receipt["runtime_delivery"]={{"publish_time_s",publish},{"receive_time_s",receive}};
    const auto released=packet_from_receipt(receipt);
    state_->identity=receipt_detail::identity(released);state_->derived.reset();return receipt;
  }
  /** @brief 仅为当前已完整验证且原样释放的receipt授权原H消费；未验证输入抛异常。 */
  void authorize_continuity(const Json & receipt)
  {
    receipt_detail::need(state_->identity&&receipt_detail::identity(packet_from_receipt(receipt))==*state_->identity&&
      state_->continuous&&receipt_detail::continuous_identity(receipt)==*state_->continuous,
      "SOURCE_CONTINUITY_NOT_VERIFIED");
    state_->derived=receipt_detail::identity(packet_from_receipt(receipt,ConsumerProfile::kCertifiedHorizon));
  }
  /** @brief 首次实际terminal采用后固定第二确认证书身份；不复制命令或授新资格。 */
  void pin(const Json & receipt)
  {
    const auto derived=receipt_detail::identity(packet_from_receipt(receipt,ConsumerProfile::kCertifiedHorizon));
    receipt_detail::need(state_->derived&&derived==*state_->derived&&state_->continuous&&
      receipt_detail::continuous_identity(receipt)==*state_->continuous,"SOURCE_PIN_NOT_CURRENT_VERIFIED");
    state_->pinned=derived;state_->pinned_continuous=state_->continuous;
  }
  /** @brief 原恢复/ACK/完成时清除terminal固定身份，不改变最新已验证来源。 */
  void clear_pin() {state_->pinned.reset();state_->pinned_continuous.reset();}
  /** @brief 来源失败/epoch或generation重置时撤销全部消费者授权，不降级成H0。 */
  void invalidate() {state_->identity.reset();state_->derived.reset();state_->continuous.reset();clear_pin();}
  /** @brief 仅接受最新或实际采用后固定的完整身份；每个派生profile均须原receipt授权。 */
  ContactOfflinePredictionValidator validator() const
  {
    const auto state=state_;
    return [state](const ContactPredictionPacket & packet,std::string * reason) {
      const auto identity=receipt_detail::identity(packet);
      const bool valid=(state->identity&&identity==*state->identity)||
        (state->derived&&identity==*state->derived)||(state->pinned&&identity==*state->pinned);
      if(!valid&&reason) {*reason="packet differs from independently verified current bounded receipt";}
      return valid;
    };
  }
  /** @brief 只接受当前完整reader原样释放的连续mean及证明身份；旧模型和任何系数改写均拒绝。 */
  std::function<bool(const Json &)> continuous_validator() const
  {
    const auto state=state_;
    return [state](const Json & receipt) {
      try {const auto identity=receipt_detail::continuous_identity(receipt);
        return (state->continuous&&identity==*state->continuous)||
          (state->pinned_continuous&&identity==*state->pinned_continuous);}
      catch(const std::exception &) {return false;}
    };
  }
private:
  struct State {std::uint64_t epoch{};std::optional<Json> identity,continuous,derived,pinned,pinned_continuous;};
  std::shared_ptr<State> state_;
};

/**
 * @brief 将本次独立源receipt与实际状态/previous绑定到原窗口和NMPC入口。
 * @param frame 当前Source结果；receipt当次完整验证结果；state/previous实际当前NED/FRD执行估计。
 * @param parameters 原冻结模型；generation原独占任务guard generation。
 * @return 原21粗节点及201连续集合映射；不读GT、不重置状态、不采用控制。
 */
inline ContactWindowInput forecast(const Json & frame,const Json & receipt,const TerminalNominalState & state,
  const TerminalNominalControl & previous,const TerminalNominalParameters & parameters,std::uint64_t generation,
  const std::optional<ContactObservedClockGrid> & grid={},double actual_now=std::numeric_limits<double>::quiet_NaN())
{
  const auto packet=packet_from_receipt(receipt,grid?ConsumerProfile::kCertifiedHorizon:ConsumerProfile::kLegacyZeroAge);
  int offset=0;
  if(grid) {
    receipt_detail::need(grid->source_tick<=grid->current_tick&&grid->current_tick-grid->source_tick<20,
      "SOURCE_CONSUMER_GRID_RANGE");
    offset=static_cast<int>(grid->current_tick-grid->source_tick);
    receipt_detail::need(packet.sequence==grid->source_tick+1&&
      contact_observed_grid_start(*grid,packet.origin_time_s,actual_now,offset),"SOURCE_CONSUMER_GRID_IDENTITY");
  }
  const double now=grid?actual_now:packet.receive_time_s;
  receipt_detail::need(receipt.at("sequence")==frame.at("tick")&&receipt.at("origin_s")==frame.at("origin"),
    "SOURCE_FORECAST_RECEIPT_MISMATCH");
  ContactWindowInput out;auto & f=out.forecast;f.packet=packet;auto & r=f.request;
  r.x0=state;r.previous_control=previous;r.parameters=parameters;r.expected_epoch=packet.epoch;
  r.request_sequence=packet.sequence;r.request_time_s=now;r.initial_node_index=offset;r.observed_clock_grid=grid;
  auto & t=r.trajectory;t.epoch=packet.epoch;t.epoch_origin_s=t.source_time_s=t.evaluation_time_s=packet.origin_time_s;
  if(!grid) {t.evaluation_time_s=packet.receive_time_s;}
  t.provenance=packet.artifact_id;t.known_synthetic=false;
  t.prediction_contract=TerminalSyntheticDeckTrajectory::kObservedBoundedPredictionContract;
  for(std::size_t k=0;k<packet.points.size();++k) {
    const auto & mean=packet.points[k].mean;
    if(k>=static_cast<std::size_t>(10*offset)) {
      f.points.push_back({k==static_cast<std::size_t>(10*offset)?now:packet.origin_time_s+mean.relative_time_s,k});
    }
    if(k%10!=0) {continue;}
    TerminalDeckNode node;node.position_ned_m=mean.position_ned_m;node.velocity_ned_mps=mean.velocity_ned_mps;
    node.orientation_deck_up_to_ned=mean.orientation_deck_to_ned;
    node.angular_velocity_deck_radps=mean.orientation_deck_to_ned.toRotationMatrix().transpose()*mean.angular_velocity_ned_radps;
    t.node_times_s.push_back(mean.relative_time_s);t.nodes.push_back(node);
    if(k>static_cast<std::size_t>(10*offset)&&mean.relative_time_s<=packet.channels[0].trusted_horizon_s) {
      out.terminal_times_s.push_back(packet.origin_time_s+mean.relative_time_s);
    }
  }
  auto & initial=f.initial;initial.clock=packet.clock;initial.epoch=packet.epoch;
  initial.expected_generation=generation;initial.source_sequence=packet.sequence;
  initial.now_s=initial.execution_anchor_time_s=initial.interval_begin_s=initial.interval_end_s=now;
  initial.point_index=10*offset;
  initial.execution.state=state;initial.execution.previous_control=initial.execution.control=previous;
  initial.execution.parameters=parameters;initial.execution.uav_motion={5.,20.,3.,4.};
  initial.execution.uav={.0001,.0001,.0001,.0001};
  f.thrust_error_n=.001;f.rate_error_radps=.0001;f.reserve_constraint_margins=true;
  return out;
}
}
