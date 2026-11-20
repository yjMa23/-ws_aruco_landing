// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "physical_forecast.hpp"
#include "../contact_query_slot_offline/query_slot.hpp"
#include "../contact_positive_dual_offline/purify.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include "../contact_demand_publication_offline/envelope.hpp"
#include <algorithm>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
namespace aruco_precision_landing_cpp::observed_static_offline
{
namespace
{
using Json=nlohmann::json;
namespace f=incremental_halfspace_offline;
namespace n=native_support_offline;
namespace c=native_continuous_offline;
namespace interval=joint_strip_offline;
using I=interval::Interval;
using Problem=n::Problem;
using Mean=demand_publication_offline::Mean;
using Query=std::pair<double,int>;
const std::array<Query,9> base_queries{{{0.,0},{.45,0},{.5,0},{.55,0},{1.,0},{0.,1},{.5,1},{1.,1},{0.,2}}};
const std::array<Query,2> translation_queries{{{.5,0},{.55,0}}};
constexpr const char * schema="physical_forecast_v1";
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
void mode()
{
#ifdef __FAST_MATH__
  throw std::runtime_error("PHYSICAL_FORECAST_FAST_MATH");
#endif
  need(std::numeric_limits<double>::is_iec559&&std::fegetround()==FE_TONEAREST,"PHYSICAL_FORECAST_ROUNDING");
#if defined(__x86_64__)
  need((_mm_getcsr()&0xe040)==0,"PHYSICAL_FORECAST_FENV");
#endif
}
I meet(I a,I b)
{
  const double lo=std::max(a.lo,b.lo),hi=std::min(a.hi,b.hi);
  if(lo>hi) {throw std::runtime_error("PHYSICAL_FORECAST_EMPTY_INTERSECTION");}return I(lo,hi);
}
f::Specification specification(const Json & j,int axis)
{
  f::Specification s;s.channel=axis;s.first=j.at("first");s.reference=j.at("reference");s.offset=j.at("offset");
  s.amplitude=j.at("amplitude");s.frequency=j.at("frequency");s.radius=j.at("radius");s.harmonic=j.at("harmonic");
  s.product_factor=j.at("product_factor");s.scale=j.at("scale").get<std::vector<double>>();
  need(s.scale.size()==(s.harmonic?7u:2u)&&std::isfinite(s.first)&&std::isfinite(s.reference)&&
    std::isfinite(s.offset)&&std::isfinite(s.amplitude)&&s.amplitude>=0.&&std::isfinite(s.frequency)&&
    std::isfinite(s.radius)&&s.radius>=0.&&std::isfinite(s.product_factor)&&
    std::all_of(s.scale.begin(),s.scale.end(),[](double x){return std::isfinite(x)&&x>0.;}),"PHYSICAL_FORECAST_SPEC");
  need(s.harmonic||s.amplitude==0.,"PHYSICAL_FORECAST_AFFINE_AMPLITUDE");return s;
}
Problem problem(const Json & model)
{
  const auto & p=model.at("problem");return {p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};
}
struct Direction {std::vector<double> q;double pad{};};
Direction direction(const f::Specification & s,double center,double radius,double W,I elapsed,int derivative)
{
  if(!s.harmonic) {const auto d=f::basis_direction(s,elapsed,derivative);return {d.q,d.pad};}
  const I w(center),w2=interval::square(w);const auto trig=interval::sine_cosine(w*elapsed);
  std::array<I,4> coefficients{};
  if(derivative==0) {coefficients={I(s.scale[0]),I(s.scale[1])*elapsed,I(s.scale[2])*trig[0],I(s.scale[3])*(trig[1]-I(1.))};}
  else if(derivative==1) {coefficients[1]=I(s.scale[1]);coefficients[2]=I(s.scale[2])*w*trig[1];coefficients[3]=-I(s.scale[3])*w*trig[0];}
  else {coefficients[2]=-I(s.scale[2])*w2*trig[0];coefficients[3]=-I(s.scale[3])*w2*trig[1];}
  Direction out;out.q.resize(7);I rounding;
  for(int j=0;j<4;++j) {out.q[j]=coefficients[j].midpoint();rounding=rounding+I((coefficients[j]-I(out.q[j])).magnitude());}
  I factor(elapsed.magnitude());
  if(derivative==1) {factor=interval::root(I(1.)+interval::square(I(W))*interval::square(elapsed));}
  if(derivative==2) {factor=I(W)*interval::root(I(4.)+interval::square(I(W))*interval::square(elapsed));}
  out.pad=(rounding+I(s.amplitude)*I(radius)*factor).hi;return out;
}
void append(Problem & p,const std::vector<double> & q,double upper)
{p.a.insert(p.a.end(),q.begin(),q.end());p.b.push_back(upper);}
Problem bin_problem(const Problem & original,const f::Specification & s,const std::vector<f::Measurement> & history,
  double left,double right,double & center,double & radius,double & W)
{
  if(!s.harmonic) {return original;}
  const I domain=I(s.frequency)+I(s.scale[6])*I(left,right);center=domain.midpoint();
  radius=std::max((I(center)-I(domain.lo)).hi,(I(domain.hi)-I(center)).hi);W=std::max(domain.magnitude(),std::abs(center));
  Problem p=original;
  const std::array<std::array<int,2>,8> normals{{{{1,0}},{{2,1}},{{1,1}},{{1,2}},{{0,1}},{{-1,2}},{{-1,1}},{{-2,1}}}};
  for(const auto & normal:normals) {for(int sign:{-1,1}) {
      const I x=I(s.scale[2])*I(sign*normal[0]),y=I(s.scale[3])*I(sign*normal[1]);std::vector<double> q(7);q[2]=x.midpoint();q[3]=y.midpoint();
      const I rhs=I(s.amplitude)*interval::root(I(normal[0]*normal[0]+normal[1]*normal[1]));
      append(p,q,(rhs+I((x-I(q[2])).magnitude())+I((y-I(q[3])).magnitude())).hi);
  }}
  std::vector<double> face(7);face[6]=-1.;append(p,face,-left);face[6]=1.;append(p,face,right);
  for(const auto & observation:history) {
    const auto d=direction(s,center,radius,W,I(observation.time)-I(s.reference),0);
    const I value=I(observation.value)-I(s.offset),error=I(observation.epsilon)+I(d.pad);
    append(p,d.q,(value+error).hi);auto negative=d.q;for(double & v:negative) {v=-v;}append(p,negative,(-value+error).hi);
  }return p;
}
struct Certificate {std::vector<int> rows;std::vector<double> weights;double upper{};};
Certificate certify(const Problem & p,const std::vector<double> & q,const std::vector<int> & rows,const std::vector<double> & weights)
{
  need(rows.size()==weights.size(),"PHYSICAL_FORECAST_CERTIFICATE_SHAPE");Certificate out;std::array<I,7> columns{};I rhs;
  for(std::size_t k=0;k<rows.size();++k) {
    const int row=rows[k];const double weight=weights[k];need(row>=0&&row<static_cast<int>(p.b.size())&&std::isfinite(weight)&&weight>=0.,"PHYSICAL_FORECAST_CERTIFICATE_WEIGHT");
    if(weight==0.) {continue;}out.rows.push_back(row);out.weights.push_back(weight);rhs=rhs+I(weight)*I(p.b[row]);
    for(int j=0;j<p.columns;++j) {columns[j]=columns[j]+I(weight)*I(p.a[row*p.columns+j]);}
  }
  I upper=rhs,box;for(int j=0;j<p.columns;++j) {upper=upper+I((I(q[j])-columns[j]).magnitude());box=box+I(std::abs(q[j]));}
  out.upper=upper.hi;if(box.hi<out.upper) {out.rows.clear();out.weights.clear();out.upper=box.hi;}return out;
}
Certificate support(query_slot_offline::Support & slot,const Problem & p,const std::vector<double> & q,Json & diagnostic,
  const std::function<void()> & admit,std::size_t & native_calls)
{
  admit();mode();const auto actual=slot.support(0,q);std::vector<int> rows;std::vector<double> weights;
  // Support额外插入的box面只属于提案；消去后以完整unitbox残差重新认证落盘权重。
  for(int k=0;k<actual.certificate.size;++k) {if(actual.certificate.rows[k]<static_cast<int>(p.b.size())) {
      rows.push_back(actual.certificate.rows[k]);weights.push_back(actual.certificate.weights[k]);
  }}
  auto best=certify(p,q,rows,weights);const auto & fallback=actual.fallback;
  diagnostic={{"cached",actual.cached},{"used_fallback",actual.used_fallback},{"stop",static_cast<int>(fallback.stop)},
    {"pivots",fallback.pivots},{"backend_attempted",fallback.backend_attempted},{"reported_upper",actual.upper},
    {"total_s",actual.total_s},{"purification",nullptr}};
  if(fallback.backend_attempted) {
    ++native_calls;const auto & backend=fallback.backend;
    diagnostic["native"]={{"valid",backend.valid},{"status",backend.status},{"iterations",backend.iterations},
      {"prepare_s",backend.prepare_s},{"solve_s",backend.solve_s},{"certify_s",backend.certify_s}};
    if(!backend.valid) {diagnostic["native"]["raw_failure_primal"]=backend.primal;diagnostic["native"]["raw_failure_dual"]=backend.dual;}
    if(backend.valid&&backend.dual.size()==p.b.size()) {
      auto dual=backend.dual;for(double & weight:dual) {need(std::isfinite(weight),"PHYSICAL_FORECAST_NATIVE_DUAL");weight=std::max(0.,weight);}
      admit();const double full=n::certify(p,dual,q,false);
      const auto pure=positive_dual_offline::purify(p,q,dual,full,std::chrono::steady_clock::now()+std::chrono::seconds(1));
      diagnostic["purification"]={{"valid",pure.valid},{"tight",pure.tight},{"reason",pure.reason},{"steps",pure.steps},{"pivots",pure.pivots},{"total_s",pure.total_s}};
      if(pure.valid) {auto candidate=certify(p,q,pure.rows,pure.weights);if(candidate.upper<best.upper) {best=std::move(candidate);}}
    }
  }
  admit();mode();return best;
}
I transported(const c::CurrentStateTaylor & state,const std::array<double,3> & mean,int d,I time)
{return state.error(d,time)+c::quadratic_reference(state.mean_pva(),d,time)-c::quadratic_reference(mean,d,time);}
I interpolate(const c::CurrentStateTaylor & state,const std::array<double,3> & mean,int d,
  const std::vector<I> & endpoint,const std::vector<double> & anchors,double physical,double origin,double l,double r)
{
  const auto it=std::upper_bound(anchors.begin(),anchors.end(),l);need(it!=anchors.begin()&&it!=anchors.end(),"PHYSICAL_FORECAST_ANCHOR_SEGMENT");
  const std::size_t segment=it-anchors.begin()-1;const double left=anchors[segment],right=anchors[segment+1];need(r<=right,"PHYSICAL_FORECAST_CELL_ANCHOR");
  const I time=I(origin)+I(l,r)-I(origin),clipped(std::max(left,time.lo),std::min(right,time.hi));
  const I full=I(origin)+I(left,right)-I(origin);
  const auto at=[&](double t){return (I(right)-I(t))/(I(right)-I(left))*endpoint[segment]+(I(t)-I(left))/(I(right)-I(left))*endpoint[segment+1];};
  const I a=at(clipped.lo),b=at(clipped.hi),linear(std::min(a.lo,b.lo),std::max(a.hi,b.hi));
  const auto factor=[&](double t){return (I(t)-I(left))*(I(right)-I(t))/I(2.);};
  double maximum=std::max(factor(clipped.lo).hi,factor(clipped.hi).hi);const I middle=I(left)/I(2.)+I(right)/I(2.);
  if(clipped.lo<=middle.hi&&middle.lo<=clipped.hi) {maximum=std::max(maximum,(interval::square(I(right)-I(left))/I(8.)).hi);}
  const double curvature=d==0?std::min(transported(state,mean,2,full).magnitude(),physical):state.jerk_cap();
  const double remainder=(I(curvature)*I(0.,std::max(0.,maximum))).hi;
  const double tail=std::max({0.,(I(left)-I(time.lo)).hi,(I(time.hi)-I(right)).hi});
  const double extension=(I(tail)*I(transported(state,mean,d+1,full).magnitude())).hi;
  const double clock=std::max((I(time.lo)-I(l)).magnitude(),(I(time.hi)-I(r)).magnitude());
  const double clockpad=(I(clock)*I(c::quadratic_reference(mean,d+1,full).magnitude())).hi;
  const double pad=(I(remainder)+I(extension)).hi;
  return meet(linear+I(-pad,pad),transported(state,mean,d,time))+I(-clockpad,clockpad);
}
}
PhysicalForecast build_physical_forecast(const Json & input,const PhysicalHistories & histories,
  const std::function<void(Json)> & emit,const std::function<void()> & admit)
{
  mode();need(static_cast<bool>(emit)&&static_cast<bool>(admit),"PHYSICAL_FORECAST_CALLBACK");admit();
  const double origin=input.at("origin");need(std::isfinite(origin)&&origin>0.&&input.at("axes").size()==6&&input.at("reference_axes").size()==6,"PHYSICAL_FORECAST_INPUT");
  Json identities=Json::array();std::set<int> ids;
  for(int axis=0;axis<6;++axis) {
    const auto & a=input.at("axes").at(axis);const auto & history=histories[axis];
    need(a.at("axis")==axis&&a.at("observed")==origin&&history.size()>=4&&a.at("expected_samples")==history.size()&&history.back().time==origin,"PHYSICAL_FORECAST_HISTORY_IDENTITY");
    double last=-std::numeric_limits<double>::infinity();
    for(const auto & observation:history) {need(std::isfinite(observation.time)&&std::isfinite(observation.value)&&std::isfinite(observation.epsilon)&&observation.epsilon>0.&&observation.time>last&&observation.time<=origin,"PHYSICAL_FORECAST_HISTORY");last=observation.time;}
    need(origin-history.front().time<=30.+1e-9&&!a.at("models").empty(),"PHYSICAL_FORECAST_HISTORY_EXTENT");
    const double jerk=input.at("reference_axes").at(axis).at("physical_jerk_cap");need(std::isfinite(jerk)&&jerk>=0.,"PHYSICAL_FORECAST_JERK");Json members=Json::array();int kind=-1;
    for(const auto & model:a.at("models")) {
      const auto s=specification(model.at("spec"),axis);const auto p=problem(model);const auto & key=model.at("key");const int id=model.at("id");
      need(ids.insert(id).second&&id>=0&&model.at("axis")==axis&&model.at("samples")==history.size()&&model.at("observed")==origin&&
        key.is_array()&&key.size()==4&&key.at(0)==0&&key.at(1)==axis&&key.at(2)==a.at("generation"),"PHYSICAL_FORECAST_MODEL_IDENTITY");
      need(model.at("revision").is_number_integer()&&model.at("revision").get<std::int64_t>()>=0&&s.first==history.front().time,"PHYSICAL_FORECAST_MODEL_VERSION");
      need(p.columns==static_cast<int>(s.scale.size())&&p.a.size()==p.b.size()*p.columns&&p.b.size()+(s.harmonic?18+2*history.size():0)<=2048&&
        std::all_of(p.a.begin(),p.a.end(),[](double x){return std::isfinite(x);})&&std::all_of(p.b.begin(),p.b.end(),[](double x){return std::isfinite(x);}),"PHYSICAL_FORECAST_MATRIX");
      need(kind<0||kind==static_cast<int>(s.harmonic),"PHYSICAL_FORECAST_AXIS_KIND");kind=s.harmonic;
      members.push_back({{"model_id",id},{"key",key},{"revision",model.at("revision")}});
    }
    identities.push_back({{"axis",axis},{"generation",a.at("generation")},{"samples",history.size()},{"models",members}});
  }
  const auto write=[&](Json value){admit();mode();emit(std::move(value));};
  write({{"record","physical_refinement_begin"},{"schema",schema},{"origin",origin},{"observation_sequence",input.at("observation_sequence")},
    {"base_queries",base_queries},{"translation_queries",translation_queries},{"axes",identities}});
  Json point_bounds=Json::array();Mean mean{};std::array<std::unique_ptr<c::CurrentStateTaylor>,6> states;
  std::array<std::array<std::vector<I>,2>,6> endpoints;std::array<double,6> physical{};std::size_t queries=0,native_calls=0,bins=0;
  for(int axis=0;axis<6;++axis) {
    const auto & a=input.at("axes").at(axis);std::array<std::array<double,2>,9> upper;std::array<std::array<double,2>,2> extra;
    for(auto & row:upper) {row.fill(-std::numeric_limits<double>::infinity());}for(auto & row:extra) {row.fill(-std::numeric_limits<double>::infinity());}
    const bool refine=axis<3&&a.at("models").at(0).at("spec").at("harmonic").get<bool>();
    for(const auto & model:a.at("models")) {
      const auto s=specification(model.at("spec"),axis);const auto original=problem(model);
      for(int count:s.harmonic?(refine?std::vector<int>{32,64}:std::vector<int>{32}):std::vector<int>{1}) {
        for(int index=0;index<count;++index) {
          admit();double center=0.,radius=0.,W=0.;const auto p=bin_problem(original,s,histories[axis],-1.+2.*index/count,-1.+2.*(index+1)/count,center,radius,W);
          if(count!=64&&s.harmonic) {physical[axis]=std::max(physical[axis],(I(s.amplitude)*interval::square(I(W))).hi);}
          query_slot_offline::Support slot(p);Json records=Json::array();const int total=count==64?2:9;
          for(int k=0;k<total;++k) {
            const auto query=count==64?translation_queries[k]:base_queries[k];auto d=direction(s,center,radius,W,I(origin)+I(query.first)-I(s.reference),query.second);d.pad=(I(d.pad)+I(2e-10)).hi;
            for(int sign:{-1,1}) {
              auto q=d.q;for(double & value:q) {value*=sign;}Json diagnostic;
              const auto certificate=support(slot,p,q,diagnostic,admit,native_calls);
              const double absolute=(I(certificate.upper)+I(d.pad)+(query.second==0?I(sign)*I(s.offset):I(0.))).hi;
              auto & global=count==64?extra[k][sign==1]:upper[k][sign==1];global=std::max(global,absolute);++queries;
              records.push_back({{"tau",query.first},{"derivative",query.second},{"sign",sign},{"rows",certificate.rows},{"weights",certificate.weights},
                {"linear_upper",certificate.upper},{"query_pad",d.pad},{"upper",absolute},{"diagnostic",diagnostic}});
            }
          }
          write({{"record","physical_bin"},{"schema",schema},{"axis",axis},{"model_id",model.at("id")},{"key",model.at("key")},
            {"revision",model.at("revision")},{"samples",model.at("samples")},{"observed",origin},{"bin_count",count},{"index",index},
            {"original_rows",original.b.size()},{"rows",p.b.size()},{"queries",records}});++bins;
        }
      }
    }
    Json base=Json::array(),refined=Json::array(),positions=Json::array(),velocities=Json::array();c::CurrentStateTaylor::Bounds current{};
    for(std::size_t k=0;k<base_queries.size();++k) {need(-upper[k][0]<=upper[k][1],"PHYSICAL_FORECAST_EMPTY_BOUND");base.push_back({{"tau",base_queries[k].first},{"derivative",base_queries[k].second},{"lower",-upper[k][0]},{"upper",upper[k][1]}});}
    std::array<double,3> mid{};for(int k=0;k<3;++k) {mid[k]=-upper[2*k][0]/2.+upper[2*k][1]/2.;}mean[axis]={mid[0],4.*mid[1]-3.*mid[0]-mid[2],4.*(mid[2]-2.*mid[1]+mid[0])};
    const std::array<int,3> current_indices{0,5,8};for(int d=0;d<3;++d) {current[d]={-upper[current_indices[d]][0],upper[current_indices[d]][1]};}
    states[axis]=std::make_unique<c::CurrentStateTaylor>(current,input.at("reference_axes").at(axis).at("physical_jerk_cap"));
    for(int k=0;k<5;++k) {I bound(-upper[k][0],upper[k][1]);if(refine&&(k==2||k==3)) {const int j=k-2;const I r(-extra[j][0],extra[j][1]);bound=meet(bound,r);refined.push_back({{"tau",base_queries[k].first},{"derivative",0},{"lower",r.lo},{"upper",r.hi}});}
      const double t=base_queries[k].first;positions.push_back({{"tau",t},{"lower",bound.lo},{"upper",bound.hi}});
      endpoints[axis][0].push_back(meet(bound-c::quadratic_reference(mean[axis],0,I(t)),transported(*states[axis],mean[axis],0,I(origin)+I(t)-I(origin))));
    }
    for(int k=0;k<3;++k) {const int j=k+5;const double t=base_queries[j].first;const I bound(-upper[j][0],upper[j][1]);velocities.push_back({{"tau",t},{"lower",bound.lo},{"upper",bound.hi}});
      endpoints[axis][1].push_back(meet(bound-c::quadratic_reference(mean[axis],1,I(t)),transported(*states[axis],mean[axis],1,I(origin)+I(t)-I(origin))));
    }
    point_bounds.push_back({{"axis",axis},{"base",base},{"extra64",refined},{"position",positions},{"velocity",velocities},{"current",current},{"physical_acceleration_cap",physical[axis]}});
  }
  std::array<c::Cell,200> cells{};const std::array<std::vector<double>,2> anchors{{{0.,.45,.5,.55,1.},{0.,.5,1.}}};
  const double roll=c::quadratic_reference(mean[4],1,I(0.,1.)).magnitude(),pitch=c::quadratic_reference(mean[5],1,I(0.,1.)).magnitude();
  for(int k=0;k<200;++k) {admit();auto & cell=cells[k];cell.left=k/200.;cell.right=(k+1)/200.;
    for(int axis=0;axis<6;++axis) {for(int d=0;d<3;++d) {cell.error[axis][d]=d<2?
        interpolate(*states[axis],mean[axis],d,endpoints[axis][d],anchors[d],(I(physical[axis])+I(std::abs(mean[axis][2]))).hi,origin,cell.left,cell.right):
        transported(*states[axis],mean[axis],d,I(origin)+I(cell.left,cell.right)-I(origin));}}
    c::state_error_balls(cell,roll,pitch);
  }
  admit();mode();return {mean,demand_publication_offline::snapshot(cells,mean,origin),point_bounds,
    {{"schema",schema},{"origin",origin},{"observation_sequence",input.at("observation_sequence")},{"bins",bins},{"queries",queries},{"native_calls",native_calls},{"numeric_complete",true},{"source_registered",false}}};
}
}
