// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "fixed_leaf.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::incremental_halfspace_offline
{
namespace
{
using I=joint_strip_offline::Interval;
void mode() {if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}}
Specification specification(int channel,double t,double y,double epsilon)
{
  mode();if(channel<0 || channel>=6 || !std::isfinite(t) || !std::isfinite(y) ||
    !std::isfinite(epsilon) || epsilon<=0.) {throw std::invalid_argument("invalid initial observation");}
  Specification s;s.channel=channel;s.first=t;s.reference=t+15.;s.offset=y;
  if(!std::isfinite(s.reference)) {throw std::invalid_argument("invalid reference");}
  s.amplitude=channel==2?1.:channel>=4?.35:0.;s.harmonic=s.amplitude>0.;
  const double drift=channel<3?8.:channel==3?4.:3.;
  const double width=(I(epsilon)+I(drift)*I((I(s.reference)-I(t)).magnitude())+I(2.)*I(s.amplitude)).hi;
  s.scale={width,drift};
  if(s.harmonic) {
    s.frequency=.1/2.+3./2.;s.radius=std::max((I(s.frequency)-I(.1)).hi,(I(3.)-I(s.frequency)).hi);
    int exponent;std::frexp(s.radius,&exponent);const double p=std::ldexp(1.,exponent);
    s.product_factor=s.radius/p;s.scale.insert(s.scale.end(),{s.amplitude,s.amplitude,s.amplitude*p,s.amplitude*p,s.radius});
  }
  return s;
}
native::Problem prior(const Specification & s)
{
  native::Problem p;p.columns=s.scale.size();if(!s.harmonic) {return p;}
  for(auto pair:std::array<std::array<int,2>,2>{{{2,4},{3,5}}}) {
    for(double sign:{-1.,1.}) {for(double side:{-1.,1.}) {
      std::vector<double> q(7);q[pair[1]]=side;q[pair[0]]=sign*s.product_factor;q[6]=-side*sign*s.product_factor;
      p.a.insert(p.a.end(),q.begin(),q.end());p.b.push_back(s.product_factor);
    }}
  }
  for(double c:{-1.,1.}) {for(double d:{-1.,1.}) {
    std::vector<double> q(7);q[2]=c;q[3]=d;p.a.insert(p.a.end(),q.begin(),q.end());
    p.b.push_back(joint_strip_offline::root(I(2.)).hi);
  }}return p;
}
Direction row(const Specification & spec,I s,int derivative)
{
  std::array<I,7> g{};if(derivative==0) {g[0]=I(1.);g[1]=s;}else if(derivative==1) {g[1]=I(1.);}
  if(spec.harmonic) {
    const I w(spec.frequency),w2=joint_strip_offline::square(w);const auto trig=joint_strip_offline::sine_cosine(w*s);const auto sn=trig[0],cs=trig[1];
    if(derivative==0) {g[2]=sn;g[3]=cs-I(1.);g[4]=s*cs;g[5]=-s*sn;}
    else if(derivative==1) {g[2]=w*cs;g[3]=-w*sn;g[4]=cs-w*s*sn;g[5]=-sn-w*s*cs;}
    else {g[2]=-w2*sn;g[3]=-w2*cs;g[4]=-I(2.)*w*sn-w2*s*cs;g[5]=-I(2.)*w*cs+w2*s*sn;}
  }
  Direction out;I rounding;
  for(std::size_t j=0;j<spec.scale.size();++j) {
    const I coefficient=g[j]*I(spec.scale[j]);const double middle=coefficient.midpoint();
    out.q.push_back(middle);rounding=rounding+I((coefficient-I(middle)).magnitude());
  }
  I remainder;
  if(spec.harmonic) {
    const I x(s.magnitude()),x2=joint_strip_offline::square(x);
    const std::array<I,3> factors{x2,I(2.)*x+I(3.)*x2,I(2.)+I(12.)*x+I(9.)*x2};
    remainder=I(spec.amplitude)*joint_strip_offline::square(I(spec.radius))*factors[derivative]/I(2.);
  }
  out.pad=(rounding+remainder).hi;return out;
}
native::Problem batch(const Specification & spec,const std::vector<Measurement> & history,
  const native::Problem & extra)
{
  mode();
  const int n=spec.scale.size();
  if(history.empty() || (n!=2 && n!=7) || (spec.harmonic!=(n==7)) ||
    !std::isfinite(spec.first) || !std::isfinite(spec.reference) || !std::isfinite(spec.offset) ||
    !std::isfinite(spec.amplitude) || spec.amplitude<0. || !std::isfinite(spec.frequency) ||
    !std::isfinite(spec.radius) || spec.radius<0. || !std::isfinite(spec.product_factor) ||
    extra.columns!=n || extra.a.size()!=extra.b.size()*n ||
    !std::all_of(spec.scale.begin(),spec.scale.end(),[](double v) {return std::isfinite(v) && v>0.;}))
  {throw std::invalid_argument("invalid batch specification");}
  native::Problem p=prior(spec);double previous=spec.first;
  for(std::size_t k=0;k<history.size();++k) {
    const auto & x=history[k];
    if(!std::isfinite(x.time) || !std::isfinite(x.value) || !std::isfinite(x.epsilon) || x.epsilon<=0. ||
      (k==0 && x.time!=spec.first) || (k && x.time<=previous) || x.time-spec.first>30.+1e-9)
    {throw std::invalid_argument("invalid batch history");}
    const auto d=row(spec,I(x.time)-I(spec.reference),0);const I value=I(x.value)-I(spec.offset),error=I(x.epsilon)+I(d.pad);
    p.a.insert(p.a.end(),d.q.begin(),d.q.end());for(double v:d.q) {p.a.push_back(-v);}
    p.b.push_back((value+error).hi);p.b.push_back((-value+error).hi);previous=x.time;
  }
  p.a.insert(p.a.end(),extra.a.begin(),extra.a.end());p.b.insert(p.b.end(),extra.b.begin(),extra.b.end());return p;
}
}
Direction basis_direction(const Specification & spec,joint_strip_offline::Interval s,int derivative)
{
  mode();if(derivative<0 || derivative>2 || spec.scale.size()<2 || spec.scale.size()>7) {
    throw std::invalid_argument("invalid derivative basis");
  }
  return row(spec,s,derivative);
}
FixedLeaf::FixedLeaf(int channel,double t,double y,double epsilon)
:spec_(specification(channel,t,y,epsilon)),solver_(prior(spec_),{}) {append(t,y,epsilon);}
FixedLeaf::FixedLeaf(const Specification & spec,const std::vector<Measurement> & history,
  const native::Problem & extra):spec_(spec),solver_(batch(spec,history,extra),{})
{last_=history.back().time;samples_=history.size();}
Delta FixedLeaf::append(double t,double y,double epsilon)
{
  mode();if(!std::isfinite(t) || !std::isfinite(y) || !std::isfinite(epsilon) || epsilon<=0. ||
    (samples_ && t<=last_) || t<spec_.first || t-spec_.first>30.+1e-9) {throw std::invalid_argument("invalid incremental observation");}
  const auto direction=row(spec_,I(t)-I(spec_.reference),0);const I value=I(y)-I(spec_.offset),error=I(epsilon)+I(direction.pad);
  Delta delta{direction.q,(value+error).hi,(-value+error).hi};native::Problem p;p.columns=spec_.scale.size();
  p.a=delta.q;for(double v:delta.q) {p.a.push_back(-v);}p.b={delta.positive,delta.negative};
  Delta stored=delta;solver_.append(p);delta_=std::move(stored);last_=t;++samples_;return delta;
}
Direction FixedLeaf::direction(double origin,double tau,int derivative) const
{
  mode();if(!std::isfinite(origin) || !std::isfinite(tau) || derivative<0 || derivative>2 || tau<0. || tau>1. ||
    origin<last_ || origin-last_>1. || origin-spec_.first>30.+1e-9) {throw std::invalid_argument("invalid or expired prediction");}
  auto result=row(spec_,I(origin)+I(tau)-I(spec_.reference),derivative);
  result.pad=(I(result.pad)+I(2e-10)).hi;return result;
}
}
