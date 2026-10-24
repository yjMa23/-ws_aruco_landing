// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cohort.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <cmath>
namespace aruco_precision_landing_cpp::current_cohort_offline
{
namespace
{
double finite(const Json & value)
{if(!value.is_number() || !std::isfinite(value.get<double>())) {throw std::invalid_argument("finite number required");}return value.get<double>();}
}
Query direction(const Json & model,int local,double observed,int derivative,int sign)
{
  if(local<0 || derivative<0 || derivative>2 || (sign!=-1 && sign!=1) || !std::isfinite(observed) ||
    finite(model.at("observed"))!=observed || !model.at("revision").is_number_unsigned()) {throw std::invalid_argument("current query identity");}
  const auto & v=model.at("spec");incremental_halfspace_offline::Specification s;
  s.channel=model.at("axis").get<int>();if(s.channel<0 || s.channel>5 || !v.at("harmonic").is_boolean()) {throw std::invalid_argument("axis or harmonic type");}
  s.first=finite(v.at("first"));s.reference=finite(v.at("reference"));s.offset=finite(v.at("offset"));s.amplitude=finite(v.at("amplitude"));
  s.frequency=finite(v.at("frequency"));s.radius=finite(v.at("radius"));s.product_factor=finite(v.at("product_factor"));s.harmonic=v.at("harmonic").get<bool>();
  for(const auto & x:v.at("scale")) {s.scale.push_back(finite(x));}
  if(s.reference>observed || s.first>observed) {throw std::invalid_argument("future model reference");}
  auto b=incremental_halfspace_offline::basis_direction(s,row_cone_offline::Interval(observed)-row_cone_offline::Interval(s.reference),derivative);
  for(auto & q:b.q) {q*=sign;}
  using I=row_cone_offline::Interval;const double pad=(I(b.pad)+I(2e-10)).hi;
  const I constant=I(pad)+I(sign)*I(derivative==0?s.offset:0.);
  return {local,model.at("revision").get<std::uint64_t>(),std::move(b.q),constant};
}
Json axis(const native_continuous_offline::CurrentStateTaylor::Bounds & bounds,double jerk,double observed)
{
  if(!std::isfinite(observed)) {throw std::invalid_argument("finite observed");}
  const native_continuous_offline::CurrentStateTaylor state(bounds,jerk);
  return {{"complete",true},{"H_s",0},{"current_time",observed},{"physical_jerk_cap",jerk},
    {"current_lower",{bounds[0][0],bounds[1][0],bounds[2][0]}},{"current_upper",{bounds[0][1],bounds[1][1],bounds[2][1]}},
    {"curve",{{"kind","current_state_taylor"},{"reference",observed},{"mean_pva",state.mean_pva()}}}};
}
Json runs(const Json & snapshot)
{
  const auto & cells=snapshot.at("cells");if(cells.size()!=200) {throw std::invalid_argument("all 200 cells required");}
  Json out=Json::array();bool active=false;double left=0.,right=0.;
  for(int k=0;k<200;++k) {const auto & c=cells.at(k);
    if(finite(c.at("start"))!=static_cast<double>(k)/200. || finite(c.at("end"))!=static_cast<double>(k+1)/200. || !c.at("ideal_cell_sufficient").is_boolean()) {throw std::invalid_argument("closed cell grid");}
    if(c.at("ideal_cell_sufficient").get<bool>()) {if(!active) {left=c.at("start");active=true;}right=c.at("end");}
    else if(active) {out.push_back({left,right});active=false;}
  }if(active) {out.push_back({left,right});}return out;
}
}
