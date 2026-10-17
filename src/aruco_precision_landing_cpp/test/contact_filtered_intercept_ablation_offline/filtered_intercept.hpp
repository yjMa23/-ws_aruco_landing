// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <deque>
#include <Eigen/QR>
#include "../contact_streamed_observation_offline/streamed_observation.hpp"
namespace aruco_precision_landing_cpp::filtered_intercept
{
/** @brief 原接纳时刻的KF位置；时钟s、惯性NED/m，不包含GT、原始图像或概率资格。 */
struct Sample {double time_s;Eigen::Vector3d position_ned_m;};
using Samples=std::deque<Sample>;
/**
 * @brief 在最新样本时刻对同一1.5s已滤波位置历史求CA系数，返回行p/v/a。
 * @param samples 至少6个严格递增的有限同域正时刻/NED位置，须完整位于原窗口内。
 * @return 列主元QR的3×3系数；非法/秩不足/非有限返回nullopt，无状态副作用或新资格。
 */
inline std::optional<Eigen::Matrix3d> fit(const Samples & samples)
{
  if(samples.size()<6){return std::nullopt;}
  const double now=samples.back().time_s;if(!std::isfinite(now)||now<=0.){return std::nullopt;}
  Eigen::MatrixXd design(samples.size(),3),values(samples.size(),3);
  for(std::size_t i=0;i<samples.size();++i){const auto & s=samples[i];
    if(!std::isfinite(s.time_s)||s.time_s<=0.||s.time_s<now-1.5||s.time_s>now||!s.position_ned_m.allFinite()||(i&&s.time_s<=samples[i-1].time_s)){return std::nullopt;}
    const double dt=s.time_s-now;design.row(i)<<1.,dt,.5*dt*dt;values.row(i)=s.position_ned_m.transpose();
  }
  const auto qr=design.colPivHouseholderQr();if(qr.rank()!=3){return std::nullopt;}
  const Eigen::Matrix3d c=qr.solve(values);if(!c.allFinite()){return std::nullopt;}return c;
}
/** @brief 候选只有均值/H0；base保留原完整帧，candidate不携带旧统计球或proof。 */
struct Result
{
  observed_common::Frame baseline;std::vector<observed_prediction_offline::Mean> candidate;
  bool used{false};double seconds{0.},derivative_error{0.};
};
/** @brief 同原KF历史，仅改变位置截距；所有原v/a/姿态逐字段复制，不发布/采用控制。 */
class Stream
{
public:
  /** @brief 构造原认证development stream；沿其身份/时钟门，不访问GT。 */
  Stream(const observed_common::Source & source,int scene):base_(source,scene){}
  /**
   * @brief 先实际重建base，再仅在原接纳age0时加入当前KF位置并更新截距差。
   * @param raw 原同epoch/episode/seed连续tick帧；旧预测字段由原base忽略。
   * @return 新均值恒NOT_CALIBRATED；缺测保持原shift，base失效无候选点。
   * @throws runtime_error 原身份/clock异常先于本历史更新；拟合导数不等价也拒绝，不冒称单因素。
   */
  Result next(const observed_common::Frame & raw)
  {
    const auto start=std::chrono::steady_clock::now();Result r;r.baseline=base_.next(raw);const auto & f=r.baseline;
    if(f.observation.available&&f.update_status>=0&&f.update_status<=2){
      if(f.coarse.empty()||f.raw_observation_age!=0.){throw std::runtime_error("filtered intercept needs original fresh KF position");}
      if(f.update_status==0||f.update_status==2){samples_.clear();ready_=false;shift_.setZero();coefficients_.setZero();}
      samples_.push_back({f.origin_time,f.coarse.front().p});while(samples_.front().time_s<f.origin_time-1.5){samples_.pop_front();}
      const auto c=fit(samples_);ready_=bool(c);
      if(c){coefficients_=*c;r.derivative_error=std::max((c->row(1).transpose()-f.coarse.front().v).cwiseAbs().maxCoeff(),(c->row(2).transpose()-f.coarse.front().a).cwiseAbs().maxCoeff());
        if(r.derivative_error>2e-12){throw std::runtime_error("filtered history differs from original fitted derivatives");}
        shift_=c->row(0).transpose()-f.coarse.front().p;}
    }
    r.candidate=f.coarse;r.used=f.raw_prediction_valid&&ready_;
    if(r.used){for(auto & m:r.candidate){m.p+=shift_;}}
    r.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return r;
  }
  std::size_t count()const{return samples_.size();}
  double anchor()const{return samples_.empty()?0.:samples_.back().time_s;}
  const Eigen::Matrix3d & coefficients()const{return coefficients_;}
  const Eigen::Vector3d & shift()const{return shift_;}
private:
  streamed_observation::Stream base_;Samples samples_;bool ready_{false};Eigen::Vector3d shift_{Eigen::Vector3d::Zero()};Eigen::Matrix3d coefficients_{Eigen::Matrix3d::Zero()};
};
}  // namespace aruco_precision_landing_cpp::filtered_intercept
