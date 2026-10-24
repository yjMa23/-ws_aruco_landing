// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "continuous_snapshot.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cfenv>
#include <limits>
#include <optional>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::persistent_forest_offline
{
namespace
{
using I=joint_strip_offline::Interval;
bool inside_task(double origin,double right)
{
  // TwoSum保留相加舍入残差，精确等于原1030s的cell不因区间向外舍入被误拒。
  const double sum=origin+right,z=sum-origin,error=(origin-(sum-z))+(right-z);
  return sum<1030. || (sum==1030. && error<=0.);
}
std::array<I,3> legacy_nominal(const Json & c,I absolute)
{
  const I s=absolute-I(c["reference"].get<double>()),a(c["coefficients"][0].get<double>()),b(c["coefficients"][1].get<double>()),x(c["coefficients"][2].get<double>()),y(c["coefficients"][3].get<double>()),w(c["frequency"].get<double>());
  std::array<I,3> out{I(c["offset"].get<double>())+a+b*s,b,I()};
  if(c["harmonic"].get<bool>()) {const auto trig=joint_strip_offline::sine_cosine(w*s);out[0]=out[0]+x*trig[0]+y*(trig[1]-I(1.));out[1]=b+w*x*trig[1]-w*y*trig[0];out[2]=-joint_strip_offline::square(w)*x*trig[0]-joint_strip_offline::square(w)*y*trig[1];}
  return out;
}
double ideal_gap(const std::array<I,3> & angle,const native_continuous_offline::Cell & cell)
{
  const auto y=joint_strip_offline::sine_cosine(angle[0]),r=joint_strip_offline::sine_cosine(angle[1]),p=joint_strip_offline::sine_cosine(angle[2]);
  const std::array<I,3> normal{y[1]*p[0]+y[0]*r[0]*p[1],-y[0]*p[0]+y[1]*r[0]*p[1],-r[1]*p[1]};
  std::array<I,6> delta,eta;for(int j=0;j<6;++j) {delta[j]=cell.error[j][0]+I(-2e-10,2e-10);eta[j]=I(delta[j].magnitude());}
  const I rotation=eta[3]+eta[4]+eta[5],position=joint_strip_offline::root(joint_strip_offline::square(eta[0])+joint_strip_offline::square(eta[1])+joint_strip_offline::square(eta[2]));double maximum=0.;
  for(double x:{-.125,.125}) {for(double z:{-.132,.132}) {
      const std::array<I,3> angular{I(x)*r[0]+I(z)*p[0]*r[1],-I(z)*p[1],I(x)};I linear;
      for(int j=0;j<3;++j) {linear=linear-normal[j]*delta[j]+angular[j]*delta[j+3];}
      const I arm=joint_strip_offline::root(joint_strip_offline::square(I(x))+joint_strip_offline::square(I(z))+joint_strip_offline::square(I(.005)));
      const I budget=I(linear.magnitude())+arm*joint_strip_offline::square(rotation)/I(2.)+rotation*position+I(2e-10);maximum=std::max(maximum,budget.hi);
  }}return maximum;
}
}
double ideal_gap_budget(const std::array<I,3> & angles,const native_continuous_offline::Cell & cell)
{
  if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("invalid rounding environment");}
  const auto valid=[](I x) {return std::isfinite(x.lo)&&std::isfinite(x.hi)&&x.lo<=x.hi;};
  if(!std::isfinite(cell.left) || !std::isfinite(cell.right) || cell.left<0. || cell.right>1. || cell.left>cell.right) {throw std::invalid_argument("invalid cell time");}
  for(auto x:angles) {if(!valid(x)) {throw std::invalid_argument("invalid angle");}}
  for(const auto & axis:cell.error) {for(auto x:axis) {if(!valid(x)) {throw std::invalid_argument("invalid error interval");}}}
  return ideal_gap(angles,cell);
}
Json continuous_snapshot(const Json & axes,double origin,
  const native_continuous_offline::Envelope & envelope,bool proof,const Json & held_axes)
{
  const auto started=std::chrono::steady_clock::now();if(axes.size()!=6 || !std::isfinite(origin)) {throw std::invalid_argument("six complete axes required");}
  if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}
  native_continuous_offline::Input input;std::array<double,6> rates{};Json stored_anchor=Json::array();
  const bool current=axes[0]["curve"].value("kind","")=="current_state_taylor";
  const bool held=!held_axes.is_null();
  if(held && (!current || !held_axes.is_array() || held_axes.size()!=6)) {throw std::invalid_argument("held current axes required");}
  std::array<std::array<double,3>,6> held_mean{};
  std::array<std::optional<native_continuous_offline::CurrentStateTaylor>,6> current_states;
  std::array<std::optional<native_continuous_offline::HermiteReference>,6> references;
  const auto nominal=[&](int j,int derivative,I tau) {
      if(current_states[j]) {return native_continuous_offline::quadratic_reference(held?held_mean[j]:current_states[j]->mean_pva(),derivative,
          I(origin)+tau-I(axes[j]["current_time"].get<double>()));}
      if(references[j]) {return references[j]->value(derivative,tau);}
      return legacy_nominal(axes[j]["curve"],I(origin)+tau)[derivative];
    };
  for(int j=0;j<6;++j) {
    if(!axes[j]["complete"].get<bool>()) {throw std::invalid_argument("incomplete source axis");}
    const auto & c=axes[j]["curve"];Json axis=Json::array();
    if((c.value("kind","")=="current_state_taylor")!=current) {throw std::invalid_argument("mixed reference kinds");}
    if(current) {
      const double reference=c.at("reference").get<double>();
      if(!std::isfinite(reference) || reference>origin || origin-reference>1. ||
        reference!=axes[j].at("current_time").get<double>()) {throw std::invalid_argument("invalid current reference clock");}
      const auto lower=axes[j].at("current_lower").get<std::array<double,3>>();
      const auto upper=axes[j].at("current_upper").get<std::array<double,3>>();
      native_continuous_offline::CurrentStateTaylor::Bounds bounds;
      for(int d=0;d<3;++d) {bounds[d]={lower[d],upper[d]};}
      current_states[j].emplace(bounds,axes[j].at("physical_jerk_cap").get<double>());
      if(c.at("mean_pva").get<std::array<double,3>>()!=current_states[j]->mean_pva()) {throw std::invalid_argument("current center mismatch");}
      if(held) {
        const auto & old=held_axes.at(j);const auto & curve=old.at("curve");
        if(!old.at("complete").get<bool>() || curve.at("kind")!="current_state_taylor" ||
          old.at("current_time").get<double>()!=reference || curve.at("reference").get<double>()!=reference ||
          old.at("physical_jerk_cap").get<double>()!=current_states[j]->jerk_cap()) {throw std::invalid_argument("held clock or physical cap mismatch");}
        const auto lo=old.at("current_lower").get<std::array<double,3>>(),hi=old.at("current_upper").get<std::array<double,3>>();
        for(int d=0;d<3;++d) {bounds[d]={lo[d],hi[d]};}
        const native_continuous_offline::CurrentStateTaylor old_state(bounds,current_states[j]->jerk_cap());
        held_mean[j]=curve.at("mean_pva").get<std::array<double,3>>();
        if(held_mean[j]!=old_state.mean_pva()) {throw std::invalid_argument("held center mismatch");}
      }
      rates[j]=nominal(j,1,I(0.,1.)).magnitude();continue;
    }
    if(c.contains("kind")) {
      if(c["kind"]!="support_midpoint_hermite" || !c["reference"].is_number() || c["reference"].get<double>()!=origin ||
        c["anchors"]!=Json({.05,.25,1.})) {throw std::invalid_argument("reference kind or clock mismatch");}
      if(!c["centers"].is_array() || c["centers"].size()!=3) {throw std::invalid_argument("invalid reference centers");}
      for(const auto & row:c["centers"]) {
        if(!row.is_array() || row.size()!=3) {throw std::invalid_argument("invalid reference center row");}
        for(const auto & x:row) {if(!x.is_number()) {throw std::invalid_argument("nonnumeric reference center");}}
      }
      references[j].emplace(c["centers"].get<native_continuous_offline::HermiteReference::Centers>());
    }
    for(int d=0;d<3;++d) {
      Json derivative=Json::array();for(int k=0;k<3;++k) {
        const double tau=std::array<double,3>{.05,.25,1.}[k];const auto mean=nominal(j,d,I(tau));
        const double lo=axes[j]["lower"][d][k],hi=axes[j]["upper"][d][k];input.anchor[j][d][k]=I(lo,hi)-mean+I(-2e-10,2e-10);derivative.push_back({input.anchor[j][d][k].lo,input.anchor[j][d][k].hi});
      }axis.push_back(derivative);
    }stored_anchor.push_back(axis);
    if(references[j]) {
      const auto caps=references[j]->derivative_caps456();
      for(int k=0;k<3;++k) {input.derivative_cap[j][k]=(I(axes[j]["physical_derivative_cap456"][k].get<double>())+I(caps[k])).hi;}
      rates[j]=references[j]->value(1,I(0.,1.)).magnitude();
    }else {
      const I amplitude=c["harmonic"].get<bool>()?joint_strip_offline::root(joint_strip_offline::square(I(c["coefficients"][2].get<double>()))+joint_strip_offline::square(I(c["coefficients"][3].get<double>()))):I();
      const I frequency(std::abs(c["frequency"].get<double>()));
      for(int k=0;k<3;++k) {I power(1.);for(int d=0;d<k+4;++d) {power=power*frequency;}input.derivative_cap[j][k]=(I(axes[j]["physical_derivative_cap456"][k].get<double>())+amplitude*power).hi;}
      rates[j]=(I(std::abs(c["coefficients"][1].get<double>()))+amplitude*frequency).hi;
    }
  }
  input.roll_rate_max=rates[4];input.pitch_rate_max=rates[5];
  auto cells=current?std::array<native_continuous_offline::Cell,200>{}:envelope.predict(input);
  if(current) {for(int k=0;k<200;++k) {
      auto & cell=cells[k];cell.left=static_cast<double>(k)/200.;cell.right=static_cast<double>(k+1)/200.;
      for(int j=0;j<6;++j) {for(int d=0;d<3;++d) {
          const I h=I(origin)+I(cell.left,cell.right)-I(axes[j]["current_time"].get<double>());
          cell.error[j][d]=current_states[j]->error(d,h);
          if(held && held_mean[j]!=current_states[j]->mean_pva()) {
            // 系数差先外包再求同一多项式，避免两个完整参考相减的区间依赖膨胀。
            std::array<I,3> delta;for(int k=0;k<3;++k) {delta[k]=I(current_states[j]->mean_pva()[k])-I(held_mean[j][k]);}
            const I shift=d==0?delta[0]+h*delta[1]+joint_strip_offline::square(h)*delta[2]/I(2.):(d==1?delta[1]+h*delta[2]:delta[2]);
            cell.error[j][d]=cell.error[j][d]+shift;
          }
      }}
      native_continuous_offline::state_error_balls(cell,rates[4],rates[5]);
  }}
  Json output_cells=Json::array();double best=std::numeric_limits<double>::infinity(),longest=0.,run_start=0.;bool running=false;std::size_t inside=0;
  for(const auto & cell:cells) {
    std::array<I,3> angle;for(int j=0;j<3;++j) {angle[j]=nominal(j+3,0,I(cell.left,cell.right))+I(-2e-10,2e-10);}
    const double budget=ideal_gap(angle,cell);const bool in_task=inside_task(origin,cell.right),good=in_task && budget<.005;
    if(in_task) {best=std::min(best,budget);}
    if(good) {++inside;if(!running) {run_start=cell.left;running=true;}longest=std::max(longest,(I(cell.right)-I(run_start)).lo);}else {running=false;}
    if(proof) {
      Json error=Json::array();for(const auto & axis:cell.error) {Json row=Json::array();for(const auto & value:axis) {row.push_back({value.lo,value.hi});}error.push_back(row);}
      output_cells.push_back({{"start",cell.left},{"end",cell.right},{"axis_error",error},{"balls",cell.balls},{"ideal_gap_budget_m",budget},{"ideal_cell_sufficient",good},{"inside_original_task",in_task}});
    }
  }
  Json out={{"rate",{input.roll_rate_max,input.pitch_rate_max}},{"ideal_inside_cells",inside},{"minimum_inside_ideal_gap_m",std::isfinite(best)?Json(best):Json(nullptr)},{"longest_ideal_run_s",longest},{"H_s",0},{"not_reachable_window",true}};
  if(current) {out["kind"]="current_state_taylor";}
  else {out["anchor"]=stored_anchor;out["derivative_cap456"]=input.derivative_cap;}
  if(held) {out["held_reference_comparison"]=true;}
  if(proof) {out["cells"]=output_cells;}out["whole_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();return out;
}
}
