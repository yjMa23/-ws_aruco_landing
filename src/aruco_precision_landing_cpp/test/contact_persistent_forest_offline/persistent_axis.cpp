// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "persistent_axis.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include "../contact_native_forest_offline/equilibrated.hpp"
#include <algorithm>
#include <chrono>
#include <cfenv>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::persistent_forest_offline
{
namespace
{
namespace f=incremental_halfspace_offline;
namespace n=native_support_offline;
namespace nf=native_forest_offline;
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
Json spec_json(const f::Specification & s)
{return {{"first",s.first},{"reference",s.reference},{"offset",s.offset},{"amplitude",s.amplitude},{"frequency",s.frequency},{"radius",s.radius},{"harmonic",s.harmonic},{"product_factor",s.product_factor},{"scale",s.scale}};}
f::Specification spec_from(const Json & j,int axis)
{
  f::Specification s;s.channel=axis;s.first=j["first"];s.reference=j["reference"];s.offset=j["offset"];s.amplitude=j["amplitude"];s.frequency=j["frequency"];s.radius=j["radius"];s.harmonic=j["harmonic"];s.product_factor=j["product_factor"];s.scale=j["scale"].get<std::vector<double>>();return s;
}
Json result_json(const query_slot_offline::Result & r,const std::vector<double> & q)
{
  const auto & c=r.certificate;Json out={{"q",q},{"bound",r.upper},{"sparse_bound",c.bound},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},{"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},{"cached",r.cached},{"backend_basis_prepared",r.backend_basis_prepared},{"backend_attempted",r.fallback.backend_attempted},{"used_backend",r.fallback.used_backend},{"new_rows_checked",r.new_rows_checked},{"total_s",r.total_s},{"backend",nullptr}};
  if(r.used_fallback) {
    const auto & b=r.fallback;out["fallback"]={{"stop",static_cast<int>(b.stop)},{"pivots",b.pivots},{"primal",b.primal},{"max_violation",b.max_violation},{"cache_s",b.cache_s},{"basis_s",b.basis_s},{"scan_s",b.scan_s},{"pivot_s",b.pivot_s},{"certify_s",b.certify_s},{"total_s",b.total_s}};
  }
  if(r.fallback.backend_attempted) {
    const auto & b=r.fallback.backend;out["backend"]={{"valid",b.valid},{"status",b.status},{"iterations",b.iterations},{"bound",b.valid?Json(b.certified_bound):Json(nullptr)},{"primal",b.primal},{"dual",b.dual},{"prepare_s",b.prepare_s},{"solve_s",b.solve_s},{"certify_s",b.certify_s},{"total_s",b.total_s}};
  }return out;
}
bool failed(const query_slot_offline::Result & r)
{return r.fallback.backend_attempted && !r.fallback.backend.valid;}
}
Json make_midpoint_reference(const Json & lower,const Json & upper,double origin)
{
  if(!std::isfinite(origin) || !lower.is_array() || !upper.is_array() || lower.size()!=3 || upper.size()!=3)
  {throw std::invalid_argument("invalid midpoint reference");}
  Json centers=Json::array();
  for(int d=0;d<3;++d) {
    if(!lower[d].is_array() || !upper[d].is_array() || lower[d].size()!=3 || upper[d].size()!=3) {throw std::invalid_argument("invalid reference anchors");}
    Json row=Json::array();for(int k=0;k<3;++k) {
      if(!lower[d][k].is_number() || !upper[d][k].is_number()) {throw std::invalid_argument("nonnumeric reference interval");}
      const double lo=lower[d][k],hi=upper[d][k];
      if(!std::isfinite(lo) || !std::isfinite(hi) || lo>hi) {throw std::invalid_argument("invalid reference interval");}
      row.push_back(lo/2.+hi/2.);
    }centers.push_back(row);
  }
  return {{"kind","support_midpoint_hermite"},{"reference",origin},
    {"anchors",{.05,.25,1.}},{"centers",centers}};
}
std::array<double,2> product_support_bounds(const f::Specification & s,
  const std::array<std::array<double,2>,2> & ranges)
{
  if(!s.harmonic || s.scale.size()!=7 || !std::isfinite(s.radius) || s.radius<0. ||
    !std::all_of(s.scale.begin(),s.scale.end(),[](double x) {return std::isfinite(x) && x>0.;}))
  {throw std::invalid_argument("invalid product coordinates");}
  if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}
  std::array<double,2> out;
  for(int j=0;j<2;++j) {
    const auto & v=ranges[j];if(!std::isfinite(v[0]) || !std::isfinite(v[1]) || v[0]>v[1] || v[0]<-1. || v[1]>1.) {throw std::invalid_argument("invalid coefficient range");}
    out[j]=std::min(1.,(I(s.radius)*I(s.scale[2+j])*I(std::max(std::abs(v[0]),std::abs(v[1])))/I(s.scale[4+j])).hi);
  }return out;
}
Axis::Axis(int axis,const History & h,double origin,Sink sink,bool contract_rhs,bool contract_products,ProposalSink proposals,bool defer,Ownership ownership)
:ownership_(ownership),axis_(axis),contract_rhs_(contract_rhs),contract_products_(contract_products),history_(h),sink_(std::move(sink)),proposal_sink_(std::move(proposals)),initialization_origin_(origin)
{
  if(ownership_.count<1||ownership_.count>4096||ownership_.index<-1||ownership_.index>=ownership_.count||(ownership_.index==-1&&ownership_.count!=1)) {throw std::invalid_argument("invalid model ownership");}
  if(contract_products_ && !contract_rhs_) {throw std::invalid_argument("product contraction requires RHS versions");}
  initializer_=std::make_unique<nf::Builder>(axis,history_,origin,[this](const Json & node) {
    auto event=node;event["record"]="bootstrap_node";sink_(std::move(event));
    if(node["kind"]!="RETAINED") {return;}
    if(ownership_.index>=0) {population_.push_back(node["id"]);if((population_.size()-1)%ownership_.count!=static_cast<std::size_t>(ownership_.index)) {return;}}
    Leaf l;l.id=node["id"];l.spec=spec_from(node["spec"],axis_);l.spec.amplitude=node["cap"];l.interval=node["interval"];l.initial_samples=history_.size();l.row_caps.assign(history_.size(),l.spec.amplitude);
    l.extra.columns=l.spec.scale.size();l.extra.a=node["extra_a"].get<std::vector<double>>();l.extra.b=node["extra_b"].get<std::vector<double>>();
    if(contract_products_ && l.spec.harmonic) {
      l.product_bounds=product_support_bounds(l.spec,node["ranges"].get<std::array<std::array<double,2>,2>>());
      for(int j=0;j<2;++j) {for(int sign:{1,-1}) {
          std::vector<double> q(l.extra.columns);q[j+4]=sign;l.extra.a.insert(l.extra.a.end(),q.begin(),q.end());l.extra.b.push_back(l.product_bounds[j]);
      }}
    }
    const f::FixedLeaf initial(l.spec,history_,l.extra);l.support=std::make_unique<query_slot_offline::Support>(initial.problem());
    if(contract_products_ && l.spec.harmonic) {
      l.product_start=initial.problem().b.size()-4;
      sink_({{"record","product_bounds_initialized"},{"axis",axis_},{"leaf",l.id},{"initial_samples",history_.size()},
        {"old_initial_rows",l.product_start},{"initial_rows",l.product_start+4},{"ranges",node["ranges"]},
        {"product_bounds",l.product_bounds},{"extra_a",l.extra.a},{"extra_b",l.extra.b},{"H_s",0}});
    }
    for(const auto & support:node["supports"]) {
      const int k=support["tau"]==.05?0:support["tau"]==.25?1:2;
      const int slot=2*(support["derivative"].get<int>()*3+k)+(support["sign"].get<int>()==1);
      auto rows=support["certificate"]["rows"].get<std::vector<int>>();
      // 4个派生面位于旧原行之后、稳定box之前；旧box候选须显式平移。
      if(l.product_start>=0) {for(int & i:rows) {if(i>=l.product_start) {i+=4;}}}
      if(!l.support->prime(slot,rows)) {
        const auto q=support["q"].get<std::vector<double>>();const auto r=l.support->support(slot,q);count(r);
        if(failed(r)) {auto e=certificate_record(l,{result_json(r,q)});e["record"]="support_failure";e["time"]=initialization_origin_;sink_(std::move(e));}
      }
    }
    leaves_.push_back(std::move(l));
  });
  if(!defer) {while(!initialized_) {initialize_step();}}
}
void Axis::initialize_step()
{
  if(!healthy_) {throw std::runtime_error("initialization failed");}if(initialized_) {return;}
  try {
    if(!initializer_->done()) {
      initializer_->step();if(initializer_->done()) {
        const auto & summary=initializer_->result();auto record=summary;record["record"]="bootstrap_axis";sink_(std::move(record));
        if(!summary["complete"].get<bool>()||summary["phase_failures"].get<int>()||summary["support_backend_failures"].get<int>()) {throw std::runtime_error("bootstrap numerical/incomplete forest");}
      }return;
    }
    // 初始逐叶收缩也分步，避免在树结束时重新形成单个长事务。
    if(init_contract_index_<leaves_.size()) {contract(leaves_[init_contract_index_]);++init_contract_index_;return;}
    sink_({{"record","persistent_axis_initialized"},{"axis",axis_},{"extra_support_counters",counters_}});initialized_=true;initializer_.reset();
  }catch(...) {healthy_=false;throw;}
}
void Axis::append(const f::Measurement & x)
{
  if(!initialized_) {throw std::logic_error("initialization not complete");}
  if(!healthy_ || !std::isfinite(x.time) || !std::isfinite(x.value) || !std::isfinite(x.epsilon) || x.epsilon<=0. || x.time<=history_.back().time || x.time-history_.front().time>30.+1e-9) {throw std::invalid_argument("invalid persistent observation");}
  try {
    for(auto & l:leaves_) {
      if(!l.active) {continue;}
      const auto d=f::basis_direction(l.spec,I(x.time)-I(l.spec.reference),0);const I value=I(x.value)-I(l.spec.offset),error=I(x.epsilon)+I(d.pad);
      n::Problem p;p.columns=l.spec.scale.size();p.a=d.q;for(double v:d.q) {p.a.push_back(-v);}p.b={(value+error).hi,(-value+error).hi};
      l.row_caps.push_back(l.spec.amplitude);l.support->append(p);
    }
    history_.push_back(x);
  }catch(...) {healthy_=false;throw;}
}
std::size_t Axis::append_many(const std::vector<f::Measurement> & values)
{
  if(!initialized_) {throw std::logic_error("initialization not complete");}
  if(!healthy_) {throw std::invalid_argument("invalid persistent observation state");}
  double previous=history_.back().time;
  for(const auto & x:values) {
    if(!std::isfinite(x.time)||!std::isfinite(x.value)||!std::isfinite(x.epsilon)||x.epsilon<=0.||x.time<=previous||x.time-history_.front().time>30.+1e-9) {throw std::invalid_argument("invalid persistent observation batch");}previous=x.time;
  }
  if(values.empty()) {return 0;}
  for(const auto & l:leaves_) {if(l.active&&values.size()>(2048-l.support->problem().b.size())/2) {throw std::invalid_argument("observation batch row budget");}}
  try {
    auto history=history_;history.insert(history.end(),values.begin(),values.end());std::size_t calls=0;
    for(auto & l:leaves_) {
      if(!l.active) {continue;}n::Problem p;p.columns=l.spec.scale.size();p.a.reserve(2*values.size()*p.columns);p.b.reserve(2*values.size());
      for(const auto & x:values) {
        const auto d=f::basis_direction(l.spec,I(x.time)-I(l.spec.reference),0);const I value=I(x.value)-I(l.spec.offset),error=I(x.epsilon)+I(d.pad);
        p.a.insert(p.a.end(),d.q.begin(),d.q.end());for(double v:d.q) {p.a.push_back(-v);}p.b.push_back((value+error).hi);p.b.push_back((-value+error).hi);
      }
      auto caps=l.row_caps;caps.insert(caps.end(),values.size(),l.spec.amplitude);
      // 只改变矩阵扩容次数；稳定box索引、旧暖基及新增行复验义务保持原多行接口语义。
      l.support->append(p);l.row_caps.swap(caps);++calls;
    }
    history_.swap(history);return calls;
  }catch(...) {healthy_=false;throw;}
}
void Axis::count(const query_slot_offline::Result & r)
{++counters_[0];counters_[1]+=r.cached;counters_[2]+=r.fallback.backend_attempted;}
Json Axis::certificate_record(Leaf & l,const std::vector<Json> & results)
{
  const auto & p=l.support->augmented_problem();std::set<int> ids;
  const int initial=l.support->problem().b.size()-2*(history_.size()-l.initial_samples);
  for(const auto & r:results) {
    for(int i:r["rows"].get<std::vector<int>>()) {ids.insert(i);}
    if(r.value("used_backend",false)) {
      const auto dual=r["backend"]["dual"].get<std::vector<double>>();
      for(std::size_t i=0;i<dual.size();++i) {if(dual[i]!=0.) {ids.insert(i<static_cast<std::size_t>(initial)?i:i+2*p.columns);}}
    }
  }
  // A始终不变；显式RHS更新后，每个消费行须重新输出本版本实际b。
  Json pool=Json::array();for(int i:ids) {
    const auto entry=l.emitted_rows.emplace(i,l.rhs_revision);
    if(entry.second) {pool.push_back({{"id",i},{"a",std::vector<double>(p.a.begin()+i*p.columns,p.a.begin()+(i+1)*p.columns)},{"b",p.b[i]}});}
    else if(entry.first->second!=l.rhs_revision) {pool.push_back({{"id",i},{"b",p.b[i]}});entry.first->second=l.rhs_revision;}
  }
  Json event={{"axis",axis_},{"leaf",l.id},{"spec",spec_json(l.spec)},{"interval",l.interval},{"initial_samples",l.initial_samples},{"initial_rows",l.support->problem().b.size()-2*(history_.size()-l.initial_samples)},{"samples",history_.size()},{"row_caps",l.row_caps},{"extra_a",l.extra.a},{"extra_b",l.extra.b},{"row_pool",pool},{"row_pool_incremental",true},{"supports",results}};
  if(contract_rhs_) {event["rhs_revision"]=l.rhs_revision;}
  if(l.product_start>=0) {event["product_bounds"]=l.product_bounds;}return event;
}
void Axis::tighten_observations(Leaf & l,const std::array<double,2> & products)
{
  const auto & p=l.support->problem();const std::size_t initial=p.b.size()-2*(history_.size()-l.initial_samples),prior=initial-2*l.initial_samples-l.extra.b.size();
  std::vector<int> rows;std::vector<double> bounds;auto caps=l.row_caps;
  for(std::size_t k=0;k<history_.size();++k) {
    // 只减去幅值余项差的认证下界，原行的系数舍入/epsilon及A完全保留。
    const I difference=(I(caps[k])-I(l.spec.amplitude))*joint_strip_offline::square(I(l.spec.radius))*
      joint_strip_offline::square(I(history_[k].time)-I(l.spec.reference))/I(2.);
    const std::size_t first=k<l.initial_samples?prior+2*k:initial+2*(k-l.initial_samples);
    for(int sign=0;sign<2;++sign) {const int i=first+sign;const double upper=std::min(p.b[i],(I(p.b[i])-difference).hi);if(upper<p.b[i]) {rows.push_back(i);bounds.push_back(upper);}}
    caps[k]=l.spec.amplitude;
  }
  if(l.product_start>=0) {for(int j=0;j<2;++j) {for(int k=0;k<2;++k) {
        const int i=l.product_start+2*j+k;if(products[j]<p.b[i]) {rows.push_back(i);bounds.push_back(products[j]);}
  }}}
  Json event={{"record","rhs_event"},{"axis",axis_},{"leaf",l.id},{"time",history_.back().time},{"samples",history_.size()},
    {"previous_revision",l.rhs_revision},{"rhs_revision",l.rhs_revision+1},{"new_cap",l.spec.amplitude},{"changed_rows",rows.size()},{"H_s",0}};
  if(l.product_start>=0) {event["product_bounds"]=products;}
  l.support->tighten_bounds(rows,bounds);l.row_caps.swap(caps);l.product_bounds=products;++l.rhs_revision;sink_(std::move(event));
}
bool Axis::exclude_if_empty(Leaf & l)
{
  const auto & p=l.support->problem();auto r=n::solve(p,{},true);const auto original=r;Json retry=nullptr;
  if(!r.valid) {
    auto e=nf::retry_equilibrated(p,{},true);
    retry={{"raw_status",e.raw.status},{"raw_primal",e.raw.primal},{"raw_dual",e.raw.dual},{"row_scales",e.row_scales},{"mapped_dual",e.mapped.dual},{"whole_s",e.whole_s}};
    if(e.mapped.valid) {r=e.mapped;}
  }
  Json certificate=nullptr;
  if(r.valid) {
    std::vector<int> order(r.dual.size());for(std::size_t i=0;i<order.size();++i) {order[i]=i;}
    std::stable_sort(order.begin(),order.end(),[&](int a,int b) {return r.dual[a]>r.dual[b];});
    for(std::size_t limit:{static_cast<std::size_t>(p.columns+1),std::size_t(32),std::size_t(128),p.b.size()}) {
      n::Problem selected;selected.columns=p.columns;std::vector<int> ids;std::vector<double> weights;
      for(std::size_t k=0;k<std::min(limit,order.size());++k) {
        const int i=order[k];if(r.dual[i]<=0.) {continue;}ids.push_back(i);weights.push_back(r.dual[i]);selected.a.insert(selected.a.end(),p.a.begin()+i*p.columns,p.a.begin()+(i+1)*p.columns);selected.b.push_back(p.b[i]);
      }
      if(weights.empty()) {continue;}
      const double lower=n::certify(selected,weights,{},true);
      if(lower>1e-10) {
        const int initial=p.b.size()-2*(history_.size()-l.initial_samples);for(int & i:ids) {if(i>=initial) {i+=2*p.columns;}}
        certificate={{"rows",ids},{"weights",weights},{"bound",lower}};break;
      }
    }
  }
  std::vector<Json> consumed;if(!certificate.is_null()) {consumed.push_back({{"rows",certificate["rows"]},{"used_backend",false}});}
  Json event=certificate_record(l,consumed);event["supports"]=Json::array();event["record"]="phase_event";event["time"]=history_.back().time;
  event["phase"]={{"valid",r.valid},{"status",r.status},{"primal",r.primal},{"dual",r.dual},{"numeric_lower",r.valid?Json(r.certified_bound):Json(nullptr)},{"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s},{"retry",retry},{"certificate",certificate}};
  if(!original.valid) {event["phase"]["original_failure"]={{"status",original.status},{"primal",original.primal},{"dual",original.dual},{"prepare_s",original.prepare_s},{"solve_s",original.solve_s},{"certify_s",original.certify_s},{"total_s",original.total_s}};}
  const bool empty=!certificate.is_null();event["pruned"]=empty;
  if(empty&&ownership_.index>=0) {
    n::Problem selected;selected.columns=p.columns;const auto & augmented=l.support->augmented_problem();
    for(int i:certificate["rows"].get<std::vector<int>>()) {selected.a.insert(selected.a.end(),augmented.a.begin()+i*p.columns,augmented.a.begin()+(i+1)*p.columns);selected.b.push_back(augmented.b[i]);}
    l.exclusion={{"id",l.id},{"samples",history_.size()},{"revision",l.rhs_revision},{"rows",certificate["rows"]},{"weights",certificate["weights"]},{"bound",certificate["bound"]},
      {"problem",{{"columns",selected.columns},{"a",selected.a},{"b",selected.b}}}};
  }
  sink_(std::move(event));if(empty) {l.active=false;}return empty;
}
bool Axis::contract(Leaf & l)
{
  if(!l.spec.harmonic || l.contracted_samples==history_.size()) {return true;}
  std::vector<Json> results;std::vector<std::vector<double>> points;std::array<std::array<double,2>,2> ranges{};bool invalid=false;
  for(int j=0;j<2;++j) {for(int k=0;k<2;++k) {
      std::vector<double> q(l.spec.scale.size());q[j+2]=k?1.:-1.;auto r=l.support->support(18+2*j+k,q);count(r);invalid|=failed(r);ranges[j][k]=r.upper;results.push_back(result_json(r,q));
      if(proposal_sink_) {points.push_back(l.support->numeric_point(18+2*j+k));}
  }}
  if(proposal_sink_) {proposal_sink_({axis_,l.id,history_.size(),l.rhs_revision,history_.back().time,true,!invalid,l.spec,l.support->augmented_problem(),points,results});}
  if(invalid) {auto e=certificate_record(l,results);e["record"]="support_failure";e["time"]=history_.back().time;sink_(std::move(e));if(exclude_if_empty(l)) {return true;}return false;}
  for(auto & v:ranges) {v={std::max(-1.,-v[0]),std::min(1.,v[1])};}
  if(ranges[0][0]>ranges[0][1] || ranges[1][0]>ranges[1][1]) {return exclude_if_empty(l);}
  const I c(std::max(std::abs(ranges[0][0]),std::abs(ranges[0][1]))),d(std::max(std::abs(ranges[1][0]),std::abs(ranges[1][1])));
  const double cap=std::min(l.spec.amplitude,(I(l.spec.scale[2])*joint_strip_offline::root(joint_strip_offline::square(c)+joint_strip_offline::square(d))).hi);
  auto products=l.product_bounds;
  if(l.product_start>=0) {
    const auto candidate=product_support_bounds(l.spec,ranges);
    for(int j=0;j<2;++j) {products[j]=std::min(products[j],candidate[j]);}
  }
  if(cap<l.spec.amplitude || products!=l.product_bounds) {
    auto e=certificate_record(l,results);e["record"]=cap<l.spec.amplitude?"cap_event":"product_support_event";e["time"]=history_.back().time;e["old_cap"]=l.spec.amplitude;e["new_cap"]=cap;e["ranges"]=ranges;
    if(l.product_start>=0) {e["new_product_bounds"]=products;}
    sink_(std::move(e));l.spec.amplitude=cap;
    if(contract_rhs_) {tighten_observations(l,products);}
  }
  l.contracted_samples=history_.size();return true;
}
Json Axis::predict(double origin,bool proof,bool current_state)
{
  if(ownership_.index>=0&&!current_state) {throw std::invalid_argument("owner requires current-state query");}
  const auto before=counters_;auto value=predict_bounds(origin,proof,current_state);if(ownership_.index<0) {return value;}
  Json assigned=Json::array(),excluded=Json::array();for(std::size_t k=0;k<population_.size();++k) {if(k%ownership_.count==static_cast<std::size_t>(ownership_.index)) {assigned.push_back(population_[k]);}}
  for(const auto & l:leaves_) {if(!l.active) {excluded.push_back(l.exclusion);}}
  const bool empty=value.at("reason")=="EMPTY_CONDITIONAL_CLASS";value["owner_complete"]=value.at("complete").get<bool>()||empty;value["complete"]=false;
  if(empty) {value["retained"]=Json::array();value["calls"]=counters_[0]-before[0];value["cached"]=counters_[1]-before[1];value["backend_calls"]=counters_[2]-before[2];value["failures"]=0;}
  value["owner_empty"]=empty;value["owner_index"]=ownership_.index;value["owner_count"]=ownership_.count;value["generation"]=ownership_.generation;value["population"]=population_;value["assigned"]=assigned;value["excluded"]=excluded;
  value["axis"]=axis_;value["origin"]=origin;value["observed"]=history_.back().time;value["samples"]=history_.size();value["kind"]="owner_current";return value;
}
Json Axis::predict_bounds(double origin,bool proof,bool current_state)
{
  const auto start=Clock::now();const auto before=counters_;current_ready_samples_=0;
  if(!std::isfinite(origin) || origin<history_.back().time || origin-history_.front().time>30.+1e-9) {throw std::invalid_argument("invalid persistent origin");}
  if(!initialized_) {return {{"complete",false},{"reason",healthy_?"NOT_INITIALIZED":"INTERNAL_FAILURE"},{"H_s",0}};}
  if(!healthy_ || origin-history_.back().time>1.) {return {{"complete",false},{"reason",healthy_?"STALE":"INTERNAL_FAILURE"},{"H_s",0}};}
  std::array<std::array<double,3>,3> lower,upper;for(auto & x:lower) {x.fill(std::numeric_limits<double>::infinity());}for(auto & x:upper) {x.fill(-std::numeric_limits<double>::infinity());}
  std::array<double,3> derivative_cap{};double jerk=0.;const double query_time=history_.back().time;
  Json retained=Json::array();std::size_t failures=0;bool valid=true;
  try {
    for(auto & l:leaves_) {
      if(!l.active) {continue;}
      const bool contracted=contract(l);if(!contracted) {valid=false;++failures;}if(!l.active) {continue;}
      std::array<std::array<double,3>,3> lo,hi;std::vector<Json> results;std::vector<std::vector<double>> points;bool invalid=false,inverted=false;
      for(int d=0;d<3;++d) {for(int k=0;k<(current_state?1:3);++k) {
          const double tau=current_state?0.:std::array<double,3>{.05,.25,1.}[k];
          const I time=current_state?I(query_time):I(origin)+I(tau);
          auto direction=f::basis_direction(l.spec,time-I(l.spec.reference),d);const double pad=(I(direction.pad)+I(2e-10)).hi;std::array<double,2> limits;
          for(int sign:{-1,1}) {
            auto q=direction.q;for(double & x:q) {x*=sign;}auto r=l.support->support(2*(3*d+k)+(sign==1),q);count(r);invalid|=failed(r);
            limits[sign==1]=(I(r.upper)+I(pad)).hi;
            if(proposal_sink_ && current_state && !l.spec.harmonic && d==0 && k==0) {points.push_back(l.support->numeric_point(sign==1));}
            if(proof || failed(r)) {auto record=result_json(r,q);record["derivative"]=d;record["tau"]=tau;record["sign"]=sign;record["pad"]=pad;results.push_back(std::move(record));}
          }
          const I offset(d==0?l.spec.offset:0.);lo[d][k]=(offset-I(limits[0])).lo;hi[d][k]=(offset+I(limits[1])).hi;
          inverted|=lo[d][k]>hi[d][k];
      }}
      if(proposal_sink_ && current_state) {proposal_sink_({axis_,l.id,history_.size(),l.rhs_revision,query_time,false,contracted&&!invalid&&!inverted,l.spec,l.support->augmented_problem(),points,results});}
      if(invalid || inverted) {auto e=certificate_record(l,results);e["record"]="support_failure";e["time"]=origin;sink_(std::move(e));if(exclude_if_empty(l)) {continue;}valid=false;++failures;if(inverted) {return {{"complete",false},{"reason","UNRESOLVED_INVERTED_SUPPORT"},{"H_s",0},{"whole_s",elapsed(start)}};}}
      if(proof) {auto e=certificate_record(l,results);e["record"]=current_state?"current_query_proof":"query_proof";e["time"]=origin;
        if(current_state) {e["query_time"]=query_time;e["lower"]={lo[0][0],lo[1][0],lo[2][0]};e["upper"]={hi[0][0],hi[1][0],hi[2][0]};}
        else {e["lower"]=lo;e["upper"]=hi;}
        sink_(std::move(e));}
      for(int d=0;d<3;++d) {for(int k=0;k<(current_state?1:3);++k) {lower[d][k]=std::min(lower[d][k],lo[d][k]);upper[d][k]=std::max(upper[d][k],hi[d][k]);}}
      const double w=l.spec.harmonic?std::max(std::abs(l.interval[0].get<double>()),std::abs(l.interval[1].get<double>())):0.;
      for(int j=0;j<3;++j) {I power(1.);for(int k=0;k<j+4;++k) {power=power*I(w);}derivative_cap[j]=std::max(derivative_cap[j],(I(l.spec.amplitude)*power).hi);}
      if(current_state && l.spec.harmonic) {jerk=std::max(jerk,(I(l.spec.amplitude)*I(w)*I(w)*I(w)).hi);}
      retained.push_back({{"id",l.id},{"interval",l.interval},{"cap",l.spec.amplitude}});
    }
    if(retained.empty()) {return {{"complete",false},{"reason","EMPTY_CONDITIONAL_CLASS"},{"H_s",0},{"whole_s",elapsed(start)}};}
    if(current_state) {
      native_continuous_offline::CurrentStateTaylor::Bounds bounds;
      for(int d=0;d<3;++d) {bounds[d]={lower[d][0],upper[d][0]};}
      const native_continuous_offline::CurrentStateTaylor state(bounds,jerk);
      const Json curve={{"kind","current_state_taylor"},{"reference",query_time},{"mean_pva",state.mean_pva()}};
      for(int d=0;d<3;++d) {for(int k=0;k<3;++k) {
          const I h=I(origin)+I(std::array<double,3>{.05,.25,1.}[k])-I(query_time);
          const I value=native_continuous_offline::quadratic_reference(state.mean_pva(),d,h)+state.error(d,h);
          lower[d][k]=value.lo;upper[d][k]=value.hi;
      }}
      Json out={{"complete",valid},{"reason",valid?"BOUNDS":"UNRESOLVED_NUMERICAL"},{"lower",lower},{"upper",upper},
        {"current_lower",{bounds[0][0],bounds[1][0],bounds[2][0]}},{"current_upper",{bounds[0][1],bounds[1][1],bounds[2][1]}},
        {"current_time",query_time},{"physical_jerk_cap",jerk},{"retained",retained},{"curve",curve},
        {"nominal",{{"valid",true},{"method","current_state_taylor"},{"curve",curve}}},
        {"calls",counters_[0]-before[0]},{"cached",counters_[1]-before[1]},{"backend_calls",counters_[2]-before[2]},
        {"failures",failures},{"H_s",0},{"whole_s",elapsed(start)}};
      if(valid) {current_ready_samples_=history_.size();}return out;
    }
    // 支持中心仅定义可微参考；物理并集、旧观测面和执行状态保持原样。
    const auto curve=make_midpoint_reference(lower,upper,origin);
    const Json nominal={{"valid",true},{"method","support_midpoint_hermite"},{"curve",curve}};
    Json out={{"complete",valid},{"reason",valid?"BOUNDS":"UNRESOLVED_NUMERICAL"},{"lower",lower},{"upper",upper},{"retained",retained},{"physical_derivative_cap456",derivative_cap},{"nominal",nominal},{"curve",curve},{"calls",counters_[0]-before[0]},{"cached",counters_[1]-before[1]},{"backend_calls",counters_[2]-before[2]},{"failures",failures},{"H_s",0}};
    out["whole_s"]=elapsed(start);return out;
  }catch(...) {healthy_=false;throw;}
}
CurrentSupport Axis::support_current(int leaf,std::size_t samples,std::size_t revision,
  double observed,double now,const n::Problem & expected,const std::vector<double> & q)
{
  if(!initialized_||!healthy_||current_ready_samples_!=history_.size()) {throw std::logic_error("current prediction required");}
  if(samples!=history_.size()||!std::isfinite(observed)||observed!=history_.back().time||!std::isfinite(now)||now<observed||now-observed>.05) {throw std::invalid_argument("current query identity or clock");}
  auto it=std::find_if(leaves_.begin(),leaves_.end(),[&](const Leaf & l){return l.id==leaf;});
  if(it==leaves_.end()||!it->active||it->rhs_revision!=revision) {throw std::invalid_argument("current query leaf/version");}auto & l=*it;
  const auto & p=l.support->augmented_problem();
  if(expected.columns!=p.columns||expected.a.size()!=p.a.size()||expected.b.size()!=p.b.size()||
    std::memcmp(expected.a.data(),p.a.data(),p.a.size()*sizeof(double))!=0||std::memcmp(expected.b.data(),p.b.data(),p.b.size()*sizeof(double))!=0||
    q.size()!=static_cast<std::size_t>(p.columns)||!std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);})) {throw std::invalid_argument("current query P/direction");}
  try {
    if(std::fegetround()!=FE_TONEAREST||(_mm_getcsr()&0xe040)!=0) {throw std::runtime_error("current query floating point environment");}
    CurrentSupport out;out.physical_rows=l.support->problem().b.size();out.initial_rows=out.physical_rows-2*(history_.size()-l.initial_samples);
    out.raw=l.support->support(0,q);count(out.raw);out.numeric=l.support->numeric_point(0);
    if(failed(out.raw)) {healthy_=false;}return out;
  }catch(...) {healthy_=false;throw;}
}
}
