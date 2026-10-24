// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "merge.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <openssl/sha.h>
#include <algorithm>
#include <cfenv>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::owned_source_offline
{
namespace
{
using I=joint_strip_offline::Interval;
using State=native_continuous_offline::CurrentStateTaylor;
void need(bool x,const char * why) {if(!x) {throw std::invalid_argument(why);}}
double number(const Json & x) {need(x.is_number(),"finite number required");const double v=x.get<double>();need(std::isfinite(v),"finite number required");return v;}
int integer(const Json & x) {need(x.is_number_integer(),"integer required");const auto v=x.get<std::int64_t>();need(v>=0&&v<=1000000,"integer range");return static_cast<int>(v);}
Json form(const State::Bounds & bounds,double jerk,double observed,double origin,const Json & retained,std::size_t calls,std::size_t cached,std::size_t backend)
{
  const State state(bounds,jerk);std::array<std::array<double,3>,3> lower,upper;
  for(int d=0;d<3;++d) {for(int k=0;k<3;++k) {
    const I h=I(origin)+I(std::array<double,3>{.05,.25,1.}[k])-I(observed);
    const I v=native_continuous_offline::quadratic_reference(state.mean_pva(),d,h)+state.error(d,h);lower[d][k]=v.lo;upper[d][k]=v.hi;
  }}
  const Json curve={{"kind","current_state_taylor"},{"reference",observed},{"mean_pva",state.mean_pva()}};
  return {{"complete",true},{"reason","BOUNDS"},{"lower",lower},{"upper",upper},{"current_lower",{bounds[0][0],bounds[1][0],bounds[2][0]}},{"current_upper",{bounds[0][1],bounds[1][1],bounds[2][1]}},
    {"current_time",observed},{"physical_jerk_cap",jerk},{"retained",retained},{"curve",curve},{"nominal",{{"valid",true},{"method","current_state_taylor"},{"curve",curve}}},
    {"calls",calls},{"cached",cached},{"backend_calls",backend},{"failures",0},{"H_s",0}};
}
}
Json merge_current(const Json & parts,int axis,double origin)
{
  const auto start=std::chrono::steady_clock::now();
  if(std::fegetround()!=FE_TONEAREST||(_mm_getcsr()&0xe040)!=0) {throw std::runtime_error("owner merge floating point environment");}
  need(axis>=0&&axis<6&&std::isfinite(origin)&&parts.is_array()&&!parts.empty()&&parts.size()<=4096,"owner merge inputs");
  const auto & first=parts.at(0);const int count=integer(first.at("owner_count")),samples=integer(first.at("samples")),generation=integer(first.at("generation"));const double observed=number(first.at("observed"));
  need(count>=1&&static_cast<std::size_t>(count)==parts.size()&&samples>0&&origin>=observed&&origin-observed<=1.,"owner coverage or causal time");
  need(first.at("population").is_array()&&first.at("population").size()<=4096,"population shape");std::vector<int> population;
  for(const auto & x:first.at("population")) {const int id=integer(x);need(population.empty()||id>population.back(),"ordered population");population.push_back(id);}
  std::set<int> owners,covered;std::map<int,Json> leaves;State::Bounds bounds;for(auto & b:bounds) {b={std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};}
  double jerk=0.;std::size_t calls=0,cached=0,backend=0;
  for(const auto & p:parts) {
    const int owner=integer(p.at("owner_index"));need(owner<count&&owners.insert(owner).second&&integer(p.at("owner_count"))==count,"duplicate or invalid owner");
    need(p.at("kind")=="owner_current"&&p.at("complete")==false&&p.at("owner_complete")==true&&integer(p.at("axis"))==axis&&integer(p.at("samples"))==samples&&
      integer(p.at("generation"))==generation&&number(p.at("origin"))==origin&&number(p.at("observed"))==observed&&p.at("population").dump()==first.at("population").dump(),"owner frame identity");
    need(p.at("owner_empty").is_boolean()&&p.at("assigned").is_array()&&p.at("retained").is_array()&&p.at("excluded").is_array()&&p.at("H_s")==0&&integer(p.at("failures"))==0,"owner result shape");
    std::vector<int> assigned;for(std::size_t k=0;k<population.size();++k) {if(k%count==static_cast<std::size_t>(owner)) {assigned.push_back(population[k]);}}need(p.at("assigned").dump()==Json(assigned).dump(),"owner assignment");
    std::set<int> local;
    double required_jerk=0.;
    for(const auto & l:p.at("retained")) {
      const int id=integer(l.at("id"));need(std::binary_search(assigned.begin(),assigned.end(),id)&&local.insert(id).second&&leaves.emplace(id,l).second,"retained ownership");
      const double cap=number(l.at("cap"));need(cap>=0.,"amplitude cap");
      if(l.at("interval").is_null()) {need(cap==0.,"affine cap");}else {need(l.at("interval").is_array()&&l.at("interval").size()==2,"frequency interval");const double a=number(l.at("interval").at(0)),b=number(l.at("interval").at(1));need(a<=b,"frequency order");const double w=std::max(std::abs(a),std::abs(b));required_jerk=std::max(required_jerk,(I(cap)*I(w)*I(w)*I(w)).hi);}
    }
    for(const auto & e:p.at("excluded")) {
      const int id=integer(e.at("id"));need(std::binary_search(assigned.begin(),assigned.end(),id)&&local.insert(id).second&&integer(e.at("samples"))>0&&integer(e.at("samples"))<=samples,"excluded ownership");
      const auto & q=e.at("problem");native_support_offline::Problem selected{integer(q.at("columns")),q.at("a").get<std::vector<double>>(),q.at("b").get<std::vector<double>>()};const auto weights=e.at("weights").get<std::vector<double>>();
      need(std::all_of(weights.begin(),weights.end(),[](double x){return std::isfinite(x)&&x>=0.;}),"nonnegative exclusion weights");const double proof=number(e.at("bound"));double certified;
      try {certified=native_support_offline::certify(selected,weights,{},true);}catch(const std::exception &) {throw std::invalid_argument("invalid exclusion certificate");}
      need(proof>1e-10&&proof<=certified,"strict exclusion certificate");
    }
    need(local.size()==assigned.size(),"missing model");covered.insert(local.begin(),local.end());
    calls+=integer(p.at("calls"));cached+=integer(p.at("cached"));backend+=integer(p.at("backend_calls"));
    const bool empty=p.at("owner_empty");need(empty==p.at("retained").empty(),"empty owner identity");if(empty) {continue;}
    need(p.at("current_lower").is_array()&&p.at("current_upper").is_array()&&p.at("current_lower").size()==3&&p.at("current_upper").size()==3&&number(p.at("current_time"))==observed,"current bounds shape");
    State::Bounds own;for(int d=0;d<3;++d) {own[d]={number(p.at("current_lower").at(d)),number(p.at("current_upper").at(d))};need(own[d][0]<=own[d][1],"current bounds order");bounds[d][0]=std::min(bounds[d][0],own[d][0]);bounds[d][1]=std::max(bounds[d][1],own[d][1]);}
    const double j=number(p.at("physical_jerk_cap"));need(j>=required_jerk,"physical jerk cap");jerk=std::max(jerk,j);
    const auto expected=form(own,j,observed,origin,p.at("retained"),integer(p.at("calls")),integer(p.at("cached")),integer(p.at("backend_calls")));
    for(const char * key:{"lower","upper","curve","nominal"}) {need(p.at(key).dump()==expected.at(key).dump(),"owner physical prediction consistency");}
  }
  need(covered.size()==population.size(),"full population coverage");if(leaves.empty()) {throw std::runtime_error("empty conditional class");}
  Json retained=Json::array();for(const auto & [id,l]:leaves) {(void)id;retained.push_back(l);}auto out=form(bounds,jerk,observed,origin,retained,calls,cached,backend);out["owner_merged"]=true;out["whole_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;
}
std::string fingerprint(const native_support_offline::Problem & p)
{
  need((p.columns==2||p.columns==7)&&p.b.size()<=static_cast<std::size_t>(2048+2*p.columns)&&p.a.size()==p.b.size()*p.columns&&
    std::all_of(p.a.begin(),p.a.end(),[](double x){return std::isfinite(x);})&&std::all_of(p.b.begin(),p.b.end(),[](double x){return std::isfinite(x);}),"fingerprint matrix");
  if(!std::numeric_limits<double>::is_iec559||sizeof(double)!=8) {throw std::runtime_error("fingerprint requires binary64");}
  std::vector<unsigned char> data;data.reserve(24+8*(p.a.size()+p.b.size()));
  auto append=[&](std::uint64_t x){for(int k=0;k<8;++k) {data.push_back(static_cast<unsigned char>(x>>(8*k)));}};append(p.columns);append(p.a.size());append(p.b.size());
  for(const auto * v:{&p.a,&p.b}) {for(double x:*v) {std::uint64_t bits;std::memcpy(&bits,&x,8);append(bits);}}
  unsigned char hash[SHA256_DIGEST_LENGTH];if(!SHA256(data.data(),data.size(),hash)) {throw std::runtime_error("matrix hash failed");}
  std::ostringstream out;out<<std::hex<<std::setfill('0');for(unsigned char v:hash) {out<<std::setw(2)<<static_cast<int>(v);}return out.str();
}
}
