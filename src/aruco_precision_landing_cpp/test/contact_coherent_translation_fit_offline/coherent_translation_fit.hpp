// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <deque>
#include <Eigen/QR>
#include "../contact_streamed_observation_offline/streamed_observation.hpp"
namespace aruco_precision_landing_cpp::coherent_translation
{
/** @brief 同一原始位置二次多项式的p/v/a；NED、m/mps/mps2，无概率或执行资格。 */
struct State {Eigen::Vector3d p,v,a;};
/**
 * @brief 原1.5s因果窗口的原始已接纳NED位置QR拟合，不读取GT或未来数据。
 * @note 只保存最多原窗口样本；不是新统计球、控制器或生产默认。异常在写历史前拒绝。
 */
class Fit
{
public:
  /** @brief 清除本拟合历史/资格；不修改base估计器或plant。 */
  void reset() {samples_.clear();valid_=false;anchor_=0.;coefficients_.setZero();}
  /**
   * @brief 追加原门已接纳的位置并拟合同一CA多项式，少于6样本不产生fit。
   * @param time 同域单调秒；position为惯性NED原始测量m。
   * @throws invalid_argument 非有限、非正/非递增时刻，拒绝前不改变本历史。
   * @note QR秩不足/非有限保留明确invalid，不复用旧fit。
   */
  void push(double time,const Eigen::Vector3d & position)
  {
    if(!std::isfinite(time)||time<=0.||!position.allFinite()||(!samples_.empty()&&time<=samples_.back().time))
    {throw std::invalid_argument("coherent translation sample clock/value");}
    samples_.push_back({time,position});anchor_=time;
    while(samples_.front().time<time-1.5){samples_.pop_front();}
    valid_=false;if(samples_.size()<6){return;}
    Eigen::MatrixXd design(samples_.size(),3),measurements(samples_.size(),3);
    for(std::size_t i=0;i<samples_.size();++i){const double dt=samples_[i].time-time;design.row(i)<<1.,dt,.5*dt*dt;measurements.row(i)=samples_[i].position.transpose();}
    const auto qr=design.colPivHouseholderQr();if(qr.rank()!=3){return;}
    coefficients_=qr.solve(measurements);valid_=coefficients_.allFinite();
  }
  /**
   * @brief 在当前或未来时刻评价同一拟合，不修改历史；时间s，输出NED三量。
   * @return 未成fit或早于最新样本/非法时刻返回nullopt；无控制/资格副作用。
   */
  std::optional<State> at(double time) const
  {
    if(!valid_||!std::isfinite(time)||time<anchor_){return std::nullopt;}
    const double dt=time-anchor_;State s;
    s.p=coefficients_.row(0).transpose()+dt*coefficients_.row(1).transpose()+.5*dt*dt*coefficients_.row(2).transpose();
    s.v=coefficients_.row(1).transpose()+dt*coefficients_.row(2).transpose();s.a=coefficients_.row(2).transpose();
    if(!s.p.allFinite()||!s.v.allFinite()||!s.a.allFinite()){return std::nullopt;}return s;
  }
  std::size_t count()const{return samples_.size();}
  bool valid()const{return valid_;}
  double anchor()const{return anchor_;}
  const Eigen::Matrix3d & coefficients()const{return coefficients_;}
private:
  struct Sample {double time;Eigen::Vector3d position;};
  std::deque<Sample> samples_;bool valid_{false};double anchor_{0.};Eigen::Matrix3d coefficients_{Eigen::Matrix3d::Zero()};
};
/** @brief 独立均值DTO；candidate绝不携带base的联合球/proof/H1，恒为NOT_CALIBRATED。 */
struct Result
{
  observed_common::Frame baseline;
  std::vector<observed_prediction_offline::Mean> candidate;
  bool fit_used{false};double seconds{0.};
};
/** @brief 复用原stream接纳门，仅对已接纳raw位置作一致拟合，所有姿态原值不变。 */
class Stream
{
public:
  /** @brief 绑定已认证development Source/scene，沿base验证原身份；不读取GT。 */
  Stream(const observed_common::Source & source,int scene):base_(source,scene){}
  /**
   * @brief 因果消费一个原帧并输出两个模型；原base异常时不修改本fit历史。
   * @param raw 原连续tick观测，旧预测字段由base忽略。
   * @return 新候选仅均值/H0，原invalid/status/姿态保持；无控制或plant副作用。
   * @throws runtime_error base clock/identity拒绝；其发生在本fit更新之前。
   */
  Result next(const observed_common::Frame & raw)
  {
    const auto start=std::chrono::steady_clock::now();Result r;r.baseline=base_.next(raw);
    const auto & f=r.baseline;
    if(f.observation.available&&f.update_status>=0&&f.update_status<=2){
      if(f.update_status==0||f.update_status==2){fit_.reset();}
      fit_.push(f.origin_time,f.observation.relative_position+f.observation.original_body_position);
    }
    r.candidate=f.coarse;
    if(f.raw_prediction_valid&&fit_.valid()){
      r.fit_used=true;
      for(auto & m:r.candidate){const auto s=fit_.at(f.origin_time+m.tau);if(!s){throw std::runtime_error("coherent translation fit evaluation failed");}m.p=s->p;m.v=s->v;m.a=s->a;}
    }
    r.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return r;
  }
  const Fit & fit()const{return fit_;}
private:
  streamed_observation::Stream base_;Fit fit_;
};
}  // namespace aruco_precision_landing_cpp::coherent_translation
