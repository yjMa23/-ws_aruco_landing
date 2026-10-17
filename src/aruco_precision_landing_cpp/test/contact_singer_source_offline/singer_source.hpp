// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_singer_translation_offline/singer_translation.hpp"
namespace aruco_precision_landing_cpp::singer_source
{
namespace op=observed_prediction_offline;
/** @brief 当前图像对齐观测；NED/m/rad，identity不含运动profile/GT或未来信息。 */
struct Input
{
 std::string episode;unsigned seed{};std::uint64_t epoch{},sequence{};int tick{};double origin{};bool available{false};Pose3d relative_pose;Eigen::Vector3d image_body_position{Eigen::Vector3d::Zero()};
};
/** @brief 新均值源DTO；supported仅为校准支持集合，H始终0，无旧proof/球/控制资格。 */
struct Frame
{
 int status{-1},accepted_count{};bool valid{false},supported{false};double age{-1.},H{0.};std::vector<op::Mean> coarse,dense;
};
/**
 * @brief 左数值锚的Singer平移和原SO3单cell流；全域NED，无状态副作用。
 * @param left 有限单位q的左锚；d有限[0,.05]s且目标tau≤1s。
 * @return 新均值；非法数据抛invalid_argument，不赋予统计或执行资格。
 */
inline op::Mean flow(const op::Mean & left,double d)
{
 if(!op::finite(left)||!std::isfinite(d)||d<0.||d>.05||left.tau<0.||left.tau+d>1.+1e-12){throw std::invalid_argument("invalid Singer cell mean/domain");}
 op::Mean x=left;x.tau+=d;const auto f=singer_translation::matrices(d,.25).f;
 for(int axis=0;axis<3;++axis){const Eigen::Vector3d state=f*Eigen::Vector3d(left.p[axis],left.v[axis],left.a[axis]);x.p[axis]=state[0];x.v[axis]=state[1];x.a[axis]=state[2];}
 x.q=(op::rotation_exp(left.w*d+.5*left.alpha*d*d)*left.q).normalized();x.w+=left.alpha*d;if(!op::finite(x)){throw std::runtime_error("Singer flow overflow/nonfinite result");}return x;
}
/** @brief 完整21后缀Singer/SO3一致性检查，数值预算1e-12，不调用旧CA build/proof。 */
inline void validate(const std::vector<op::Mean> & coarse)
{
 if(coarse.size()!=21){throw std::invalid_argument("Singer full21 required");}
 for(std::size_t i=0;i<coarse.size();++i){if(!op::finite(coarse[i])||std::abs(coarse[i].tau-.05*i)>1e-12||(i&&op::difference(flow(coarse[i-1],.05),coarse[i])>1e-12)){throw std::invalid_argument("Singer invalid suffix or inconsistent cell");}}
}
/** @brief 全21锚和180内点，共201均值；拒绝非法末端，不据合法prefix生成部分资格。 */
inline std::vector<op::Mean> dense(const std::vector<op::Mean> & coarse)
{
 validate(coarse);std::vector<op::Mean> out;out.reserve(201);
 for(int k=0;k<=200;++k){int cell=k/10,sub=k%10;out.push_back(sub?flow(coarse[cell],sub*.005):coarse[cell]);}return out;
}
/**
 * @brief 在给定两端联合球和真实全运动界条件下传播四球；只做数学函数，不返回H。
 * @param left/right 同cell有限数值锚，L/R为m,m/s,rad,rad/s四球；d∈[0,.05]s。
 * @return 端点原球，内部按Singer二阶弦余项/三角路径/Lipschitz扩张；非法抛invalid_argument。
 */
inline op::Bounds conditional_bounds(const op::Mean & left,const op::Mean & right,const op::Bounds & l,const op::Bounds & r,double d)
{
 if(!op::finite(left)||!op::finite(right)||!op::finite(l)||!op::finite(r)||std::abs(right.tau-left.tau-.05)>1e-12||!std::isfinite(d)||d<0.||d>.05){throw std::invalid_argument("invalid conditional Singer envelope");}
 if(d==0.){return l;}if(d==.05){return r;}const auto end=flow(left,.05);const op::Bounds anchor{(end.p-right.p).norm(),(end.v-right.v).norm(),op::rotation_distance(end.q,right.q),(end.w-right.w).norm()};const double e=.05-d,linear=5.+left.a.norm(),angular=1.+left.alpha.norm();
 const auto path=[&](double a,double b){return .5*(b-a)*((left.w+left.alpha*a).norm()+(left.w+left.alpha*b).norm());};
 // 预测Singer加速度衰减；范数凸性给SO3单cell路径积分的梯形上界。
 const op::Bounds result{(e*l.p+d*(r.p+anchor.p))/.05+.5*linear*d*e+2e-12,std::min(l.v+linear*d,r.v+anchor.v+linear*e)+2e-12,std::min(l.r+3.*d+path(0.,d),r.r+anchor.r+3.*e+path(d,.05))+2e-12,std::min(l.w+angular*d,r.w+anchor.w+angular*e)+2e-12};
 if(!std::isfinite(result.p)||!std::isfinite(result.v)||!std::isfinite(result.r)||!std::isfinite(result.w)){throw std::runtime_error("Singer conditional envelope overflow");}return result;
}
/** @brief 只按对齐当前观测推进原6DoF门及冻结Singer平移；任何结果H0，无命令/GT。 */
class Producer
{
public:
 /** @brief 冻结单episode身份；非法空身份/零seed/epoch抛invalid_argument，无外部副作用。 */
 Producer(std::string episode,unsigned seed,std::uint64_t epoch):episode_(std::move(episode)),seed_(seed),epoch_(epoch),estimator_(streamed_observation::parameters()),filter_(.25)
 {if(episode_.empty()||seed_==0||epoch_==0){throw std::invalid_argument("invalid producer identity");}}
 /**
  * @brief 先核严格时钟/身份，再实际执行原观测门、冻结KF和新201连续均值。
  * @param in 当前同epoch的连续tick，严格1000+.05*tick；未接纳测量不更新新KF。
  * @return 保留原失效/age/支持集合及均值；H恒0，不使用旧球/proof。
  * @throws runtime_error 身份或时钟错误在历史更新前拒绝；数学异常硬停止不补值。
  */
 Frame next(const Input & in)
 {
  if(in.episode!=episode_||in.seed!=seed_||in.epoch!=epoch_||in.tick!=next_tick_||in.tick>600||in.sequence!=static_cast<std::uint64_t>(in.tick+1)||in.origin!=1000.+.05*in.tick){throw std::runtime_error("producer identity/clock mismatch");}
  Frame out;if(in.available){auto pose=in.relative_pose;pose.translation+=in.image_body_position;out.status=static_cast<int>(estimator_.update(pose,Eigen::Vector3d::Zero(),4,in.origin).status);}
  if(out.status==0||out.status==2){accepted_=1;}else if(out.status==1){++accepted_;}else if(out.status>=3){accepted_=0;}out.accepted_count=accepted_;filter_.observe(in.relative_pose.translation+in.image_body_position,out.status,in.origin);
  const auto prediction=estimator_.predict(in.origin);out.valid=bool(prediction);
  if(prediction){out.age=prediction->observation_age_s;
   for(const auto & point:prediction->points){op::Mean m;m.tau=point.relative_time_s;const auto state=filter_.predict(in.origin+m.tau);m.p=state.col(0);m.v=state.col(1);m.a=state.col(2);m.q=point.orientation_deck_to_ned;m.w=point.angular_velocity_ned_radps;m.alpha=point.angular_acceleration_ned_radps2;out.coarse.push_back(m);}out.dense=dense(out.coarse);
  }
  out.supported=out.valid&&out.status==1&&out.age<=1e-9&&accepted_>=20;++next_tick_;return out;
 }
 const singer_translation::Filter & filter()const{return filter_;}
private:
 std::string episode_;unsigned seed_;std::uint64_t epoch_;int next_tick_{0},accepted_{0};DeckMotionEstimator estimator_;singer_translation::Filter filter_;
};
}  // namespace aruco_precision_landing_cpp::singer_source
