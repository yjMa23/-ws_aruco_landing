// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "physical.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <cfenv>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::physical_interpolation_offline
{
namespace
{
using I=c::I;
void need(bool ok) {if(!ok) {throw std::invalid_argument("invalid physical interpolation input");}}
void mode() {need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);}
}
double physical_curvature(const c::Specification & s,std::array<double,2> w,double a)
{
  mode();need(std::isfinite(a)&&std::isfinite(s.amplitude)&&s.amplitude>=0.&&std::isfinite(w[0])&&std::isfinite(w[1])&&w[0]<=w[1]);
  const double bound=std::max(std::abs(w[0]),std::abs(w[1]));return (I(std::abs(a))+(s.harmonic?I(s.amplitude)*joint_strip_offline::square(I(bound)):I())).hi;
}
Axis prepare(const Json & data,const Json & reference,double origin,double a,double b)
{
  mode();need(std::isfinite(origin)&&std::isfinite(a)&&std::isfinite(b)&&a>=0.&&a<b&&b<=1.&&data.at("observed")==origin);
  Axis out;out.axis=data.at("axis");need(out.axis>=0&&out.axis<6);out.origin=origin;out.a=a;out.b=b;out.mean=reference.at("curve").at("mean_pva").get<std::array<double,3>>();
  const Json expected=data.value("expected_samples",Json(171));need(expected.is_number_integer());
  const auto samples=expected.get<std::int64_t>();need(samples>=4&&samples<=601);out.samples=static_cast<std::size_t>(samples);
  need(reference.at("current_time")==origin&&reference.at("curve").at("kind")=="current_state_taylor");
  const auto & models=data.at("models");need(!models.empty()&&models.size()<=4096);
  for(const auto & m:models) {
    need(m.at("axis")==out.axis&&m.at("observed")==origin&&m.at("samples")==out.samples);const auto & j=m.at("spec"),&p=m.at("problem");c::Specification s;
    s.channel=out.axis;s.harmonic=j.at("harmonic");s.first=j.at("first");s.reference=j.at("reference");s.offset=j.at("offset");s.amplitude=j.at("amplitude");s.frequency=j.at("frequency");s.radius=j.at("radius");s.product_factor=j.at("product_factor");s.scale=j.at("scale").get<std::vector<double>>();
    need(std::isfinite(s.first)&&std::isfinite(s.reference)&&std::isfinite(s.offset)&&std::isfinite(s.frequency)&&std::isfinite(s.radius)&&s.radius>=0.&&s.reference<=origin&&s.first<=origin);
    need((s.harmonic?s.scale.size()==7:s.scale.size()==2)&&p.at("columns")==s.scale.size()&&std::all_of(s.scale.begin(),s.scale.end(),[](double v){return std::isfinite(v)&&v>0.;}));
    if(s.harmonic) {const auto w=m.at("interval").get<std::array<double,2>>();need((I(w[0])-I(s.frequency)).magnitude()<=s.radius&&(I(w[1])-I(s.frequency)).magnitude()<=s.radius);}
    out.specs.push_back(s);out.models.push_back({m.at("id"),out.axis,m.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}});
    out.curvature.push_back(physical_curvature(s,s.harmonic?m.at("interval").get<std::array<double,2>>():std::array<double,2>{0.,0.},out.mean[2]));
    for(int end=0;end<2;++end) {const double h=end?b:a;const auto direction=incremental_halfspace_offline::basis_direction(s,I(origin)+I(h)-I(s.reference),0);const double pad=(I(direction.pad)+I(2e-10)).hi;out.pads[end].push_back(pad);
      for(int side=0;side<2;++side) {const int sign=side*2-1;auto q=direction.q;for(auto & value:q) {value*=sign;}const auto constant=I(pad)+I(sign)*(I(s.offset)-native_continuous_offline::quadratic_reference(out.mean,0,I(h)));
        out.queries[side][end].push_back({static_cast<int>(out.models.size()-1),m.at("revision"),std::move(q),constant});}
    }
  }return out;
}
}
