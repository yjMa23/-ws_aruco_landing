// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>
#include "../contact_streamed_observation_offline/streamed_observation.hpp"
namespace aruco_precision_landing_cpp::singer_translation
{
constexpr std::array<double,6> kTimes{0.,.25,.5,1.,2.,4.};
/** @brief 单NED轴(p,v,a)精确离散状态与过程协方差；单位m/s，j固定.02白jerk幅度。 */
struct Matrices {Eigen::Matrix3d f,q;};
/**
 * @brief 通过Van Loan块指数积分CA/Singer线性SDE，无近似截断或状态副作用。
 * @param dt 有限[0,2]秒；time为0表示CA，否则有限正相关时间s。
 * @return 精确指数F与对称Q；非法参数抛invalid_argument，非有限/非PSD抛runtime_error。
 */
inline Matrices matrices(double dt,double time)
{
 if(!std::isfinite(dt)||dt<0.||dt>2.||!std::isfinite(time)||time<0.){throw std::invalid_argument("Singer dt/time outside declared domain");}
 Eigen::Matrix3d a=Eigen::Matrix3d::Zero();a(0,1)=1.;a(1,2)=1.;if(time>0.){a(2,2)=-1./time;}
 Eigen::Matrix<double,6,6> block=Eigen::Matrix<double,6,6>::Zero();block.topLeftCorner<3,3>()=a;block(2,5)=.02*.02;block.bottomRightCorner<3,3>()=-a.transpose();
 const Eigen::Matrix<double,6,6> e=(block*dt).exp();Matrices m{e.topLeftCorner<3,3>(),Eigen::Matrix3d::Zero()};m.q=e.topRightCorner<3,3>()*m.f.transpose();m.q=(.5*(m.q+m.q.transpose())).eval();
 if(!m.f.allFinite()||!m.q.allFinite()||Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(m.q).eigenvalues().minCoeff() < -1e-10){throw std::runtime_error("invalid Singer discretization");}return m;
}
/** @brief 每轴独立因果KF；绝对NED测量、零惯性原点速度；不读取姿态或GT。 */
class Filter
{
public:
 /** @brief 构造固定CA或Singer过程；只接受预登记time，失败无外部副作用。 */
 explicit Filter(double time):time_(time){if(std::find(kTimes.begin(),kTimes.end(),time)==kTimes.end()){throw std::invalid_argument("unregistered Singer time");}}
 /**
  * @brief 原接纳0/2重置、1执行预测/Joseph更新，其余状态完全忽略测量与时刻。
  * @param z 原接纳绝对NED/m；status原门状态；now原图像时钟s。
  * @throws invalid_argument 非有限位置/正时钟，runtime_error 无初始化或不递增/超域。
  * @note 仅接纳成功后替换内部状态；不重新筛选观测、不修改原门或发布命令。
  */
 void observe(const Eigen::Vector3d & z,int status,double now)
 {
  if(status<0||status>2){return;}if(!z.allFinite()||!std::isfinite(now)||now<=0.){throw std::invalid_argument("invalid accepted Singer measurement");}
  auto x=state_;auto p=covariance_;
  if(status==0||status==2){for(int axis=0;axis<3;++axis){x[axis]<<z[axis],0.,0.;p[axis]=Eigen::Vector3d(.04,1.,1.).asDiagonal();}}
  else{
   if(!initialized_||now<=anchor_){throw std::runtime_error("Singer UPDATED clock/init violation");}const auto m=matrices(now-anchor_,time_);
   for(int axis=0;axis<3;++axis){x[axis]=m.f*x[axis];p[axis]=m.f*p[axis]*m.f.transpose()+m.q;const double r=axis==2?.015*.015:.01*.01;
    const Eigen::Vector3d k=p[axis].col(0)/(p[axis](0,0)+r);x[axis]+=k*(z[axis]-x[axis][0]);Eigen::Matrix3d c=Eigen::Matrix3d::Identity();c.col(0)-=k;
    // Joseph形式避免短时连续观测导致协方差对称性/半正定性被减法消去破坏。
    p[axis]=c*p[axis]*c.transpose()+r*k*k.transpose();p[axis]=(.5*(p[axis]+p[axis].transpose())).eval();
    if(!x[axis].allFinite()||!p[axis].allFinite()||Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(p[axis]).eigenvalues().minCoeff() < -1e-10){throw std::runtime_error("invalid Singer posterior");}
   }
  }
  state_=x;covariance_=p;anchor_=now;initialized_=true;
 }
 /** @brief 无副作用预测到绝对时钟now；未初始化/倒退/超域抛异常，返回行axis列p/v/a。 */
 Eigen::Matrix3d predict(double now)const
 {
  if(!initialized_||!std::isfinite(now)||now<anchor_){throw std::runtime_error("Singer prediction clock/init violation");}const auto m=matrices(now-anchor_,time_);Eigen::Matrix3d out;for(int axis=0;axis<3;++axis){out.row(axis)=(m.f*state_[axis]).transpose();}return out;
 }
 const std::array<Eigen::Vector3d,3> & state()const{return state_;}
 const std::array<Eigen::Matrix3d,3> & covariance()const{return covariance_;}
 double anchor()const{return anchor_;}
private:
 double time_,anchor_{0.};bool initialized_{false};std::array<Eigen::Vector3d,3> state_{Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero()};std::array<Eigen::Matrix3d,3> covariance_{Eigen::Matrix3d::Zero(),Eigen::Matrix3d::Zero(),Eigen::Matrix3d::Zero()};
};
/** @brief 原完整base与独立H0均值；不携带新连续球/资格。 */
struct Result {observed_common::Frame baseline;std::vector<observed_prediction_offline::Mean> candidate;double baseline_s{},model_s{};};
/** @brief 原stream先核identity/时钟/观测门，然后只替换平移过程均值。 */
class Stream
{
public:
 /** @brief 基于原development认证Source、scene身份及冻结time构造；无GT/控制输入。 */
 Stream(const observed_common::Source & source,int scene,double time):base_(source,scene),filter_(time){}
 /** @brief 按原连续raw推进，原失效集合完整保持；非法原时钟先拒绝且不改变新KF历史。 */
 Result next(const observed_common::Frame & raw)
 {
  const auto start=std::chrono::steady_clock::now();Result r;r.baseline=base_.next(raw);const auto middle=std::chrono::steady_clock::now();const auto & f=r.baseline;
  filter_.observe(f.observation.relative_position+f.observation.original_body_position,f.update_status,f.origin_time);r.candidate=f.coarse;
  for(auto & m:r.candidate){const auto x=filter_.predict(f.origin_time+m.tau);m.p=x.col(0);m.v=x.col(1);m.a=x.col(2);}
  r.baseline_s=std::chrono::duration<double>(middle-start).count();r.model_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-middle).count();return r;
 }
 const Filter & filter()const{return filter_;}
private:streamed_observation::Stream base_;Filter filter_;
};
}  // namespace aruco_precision_landing_cpp::singer_translation
