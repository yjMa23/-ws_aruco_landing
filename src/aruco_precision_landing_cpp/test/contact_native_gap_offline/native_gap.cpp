// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_gap.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace aruco_precision_landing_cpp::native_gap_offline
{
namespace
{
using I=joint_strip_offline::Interval;
using V=std::array<I,3>;
using M=std::array<V,3>;
I norm(const V & x) {I value;for(const auto & v:x) {value=value+joint_strip_offline::square(v);}return joint_strip_offline::root(value);}
I dot(const V & a,const V & b) {I value;for(int k=0;k<3;++k) {value=value+a[k]*b[k];}return value;}
M rotation(const Eigen::Quaterniond & q)
{
  // 对实际存储四元数归一化的精确实数旋转作外包，不把浮点点积当SO3证明。
  const I length=joint_strip_offline::root(I(q.w())*I(q.w())+I(q.x())*I(q.x())+I(q.y())*I(q.y())+I(q.z())*I(q.z()));
  const I w=I(q.w())/length,x=I(q.x())/length,y=I(q.y())/length,z=I(q.z())/length,two(2.),one(1.);
  return {{{one-two*(y*y+z*z),two*(x*y-z*w),two*(x*z+y*w)},
    {two*(x*y+z*w),one-two*(x*x+z*z),two*(y*z-x*w)},
    {two*(x*z-y*w),two*(y*z+x*w),one-two*(x*x+y*y)}}};
}
I chord(I a)
{
  constexpr double pi_up=0x1.921fb54442d19p+1;
  if(a.hi>=pi_up) {return I(2.);}
  return I(2.)*joint_strip_offline::sine_cosine(I(std::max(0.,a.lo),std::max(0.,a.hi))/I(2.))[0];
}
}
Result evaluate(const ContactUncertaintyInput & input,const Native & native)
{
  const auto start=std::chrono::steady_clock::now();Result out;
  const auto finish=[&]() {out.total_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;};
  out.base=ContactUncertaintyTightening::evaluate(input);
  if(!out.base.valid) {out.status=Status::kBaseRejected;out.reason=out.base.failure_reason;return finish();}
  if(!native.angles.allFinite()) {out.reason="nonfinite native angles";return finish();}
  for(const auto & interval:native.error) {
    if(!std::isfinite(interval[0]) || !std::isfinite(interval[1]) || interval[0]>interval[1])
    {out.reason="invalid native interval";return finish();}
  }
  try {
    std::array<I,6> error;for(int j=0;j<6;++j) {error[j]=I(native.error[j][0],native.error[j][1]);}
    const I position=norm({I(error[0].magnitude()),I(error[1].magnitude()),I(error[2].magnitude())});
    const I angle=I(error[3].magnitude())+I(error[4].magnitude())+I(error[5].magnitude());
    const auto yaw=joint_strip_offline::sine_cosine(I(native.angles[0]));const auto roll=joint_strip_offline::sine_cosine(I(native.angles[1]));const auto pitch=joint_strip_offline::sine_cosine(I(native.angles[2]));
    const I sy=yaw[0],cy=yaw[1],sr=roll[0],cr=roll[1],sp=pitch[0],cp=pitch[1];
    const M rd{{{cy*cp-sy*sr*sp,-sy*cr,cy*sp+sy*sr*cp},
      {-sy*cp-cy*sr*sp,-cy*cr,-sy*sp+cy*sr*cp},{cr*sp,-sr,-cr*cp}}};
    const M actual=rotation(input.deck.orientation_deck_up_to_ned),rb=rotation(input.state.orientation_body_frd_to_ned);
    I discrepancy;for(int i=0;i<3;++i) {for(int j=0;j<3;++j) {discrepancy=discrepancy+joint_strip_offline::square(rd[i][j]-actual[i][j]);}}
    const I orientation=angle+I(2.)*joint_strip_offline::root(discrepancy);
    if(position.hi>input.deck_error.position_m || orientation.hi>input.deck_error.orientation_rad) {
      out.status=Status::kNotContained;out.reason="native set not certified inside original deck balls";return finish();
    }
    const V normal{rd[0][2],rd[1][2],rd[2][2]};
    const M derivative{{{-sy*sp+cy*sr*cp,-cy*sp-sy*sr*cp,I()},
      {sy*cr*cp,cy*cr*cp,sr*cp},{cy*cp-sy*sr*sp,-sy*cp-cy*sr*sp,cr*sp}}};
    const I dt(input.time_error_s),up=I(input.uav.position_m)+I(input.uav_motion.speed_mps)*dt;
    const I ur=I(input.uav.orientation_rad)+I(input.uav_motion.angular_speed_radps)*dt;
    const I deck_position=I(input.deck_motion.speed_mps)*dt;
    Eigen::Matrix<double,39,1> nominal_path;Eigen::Matrix<double,42,1> nominal_terminal;
    if(!TerminalNominalModel::path_margins(input.state,input.previous_control,input.control,input.deck,input.parameters,&nominal_path) ||
      !TerminalNominalModel::terminal_margins(input.state,input.control,input.deck,input.parameters,&nominal_terminal))
    {throw std::runtime_error("nominal margins rejected after base validation");}
    out.margins=out.base;
    for(int k=0;k<4;++k) {
      V arm,w;
      for(int j=0;j<3;++j) {arm[j]=I(input.parameters.support_points_body_m[k][j])-I(input.parameters.r_bg_body_m[j]);}
      for(int j=0;j<3;++j) {w[j]=I(input.state.position_com_ned_m[j])+dot(rb[j],arm)-I(input.deck.position_ned_m[j]);}
      const I body=up+chord(ur)*norm(arm),length=norm(w);
      const I time=deck_position+chord(I(input.deck_motion.angular_speed_radps)*dt)*(length+position+body+deck_position);
      const I remainder=length*angle*angle/I(2.)+angle*position+body+time;
      I gap=dot(normal,w)-dot(normal,{error[0],error[1],error[2]});
      for(int j=0;j<3;++j) {gap=gap+dot(derivative[j],w)*error[j+3];}
      gap=gap+I(-remainder.hi,remainder.hi);out.gap[k]={gap.lo,gap.hi};
      const double lower=(gap/I(.2)).lo,upper=((I(.01)-gap)/I(.01)).lo;
      out.margins.path_lower[5*k]=std::min(nominal_path[5*k],std::max(out.base.path_lower[5*k],lower));
      out.margins.terminal_lower[5*k]=std::min(nominal_terminal[5*k],std::max(out.base.terminal_lower[5*k],lower));
      out.margins.terminal_lower[20+k]=std::min(nominal_terminal[20+k],std::max(out.base.terminal_lower[20+k],upper));
    }
    bool infeasible=false;out.margins.feasible=true;
    const auto classify=[&](const auto & margins) {for(double margin:margins) {
        const double budget=1e-9+2e-12*std::abs(margin);
        out.margins.feasible=out.margins.feasible && margin>budget;infeasible=infeasible || margin< -budget;
      }};
    classify(out.margins.path_lower);classify(out.margins.terminal_lower);
    out.margins.numerically_resolved=out.margins.feasible || infeasible;out.status=Status::kAccepted;
  }catch(const std::runtime_error & e) {out.status=Status::kNumerical;out.reason=e.what();out.margins=ContactUncertaintyResult{};}
  return finish();
}
}
