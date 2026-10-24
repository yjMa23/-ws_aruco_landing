// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "forest.hpp"
#include "equilibrated.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <openssl/evp.h>
#include <sstream>
#include <iomanip>
#include <stdexcept>
namespace aruco_precision_landing_cpp::native_forest_offline
{
namespace
{
namespace f=incremental_halfspace_offline;
namespace n=native_support_offline;
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
std::string matrix_sha(const n::Problem & p)
{
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  unsigned char digest[EVP_MAX_MD_SIZE];unsigned int size=0;
  if(!context || EVP_DigestInit_ex(context.get(),EVP_sha256(),nullptr)!=1 ||
    EVP_DigestUpdate(context.get(),p.a.data(),p.a.size()*sizeof(double))!=1 ||
    EVP_DigestUpdate(context.get(),p.b.data(),p.b.size()*sizeof(double))!=1 ||
    EVP_DigestFinal_ex(context.get(),digest,&size)!=1) {throw std::runtime_error("matrix digest failed");}
  std::ostringstream out;for(unsigned int i=0;i<size;++i) {out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(digest[i]);}return out.str();
}
struct Pool
{
  const n::Problem & p;std::map<int,Json> used;
  std::pair<std::vector<double>,double> row(int id) const
  {
    const int m=p.b.size(),columns=p.columns;std::vector<double> a(columns);
    if(id<m) {std::copy_n(p.a.begin()+id*columns,columns,a.begin());return {a,p.b[id]};}
    if(id>=m+2*columns) {throw std::runtime_error("invalid certificate row");}
    a[(id-m)/2]=(id-m)%2?-1.:1.;return {a,1.};
  }
  void add(int id) {if(!used.count(id)) {const auto r=row(id);used[id]={{"a",r.first},{"b",r.second}};}}
  Json json() const
  {Json out=Json::array();for(const auto & r:used) {out.push_back({{"id",r.first},{"a",r.second["a"]},{"b",r.second["b"]}});}return out;}
};
Json certificate(const n::Problem & p,const std::vector<double> & dual,
  const std::vector<double> & q,bool phase,std::size_t limit,Pool & pool,bool store)
{
  std::vector<int> ids(dual.size());std::iota(ids.begin(),ids.end(),0);
  std::stable_sort(ids.begin(),ids.end(),[&](int a,int b) {return dual[a]>dual[b];});
  if(ids.size()>limit) {ids.resize(limit);}n::Problem selected;selected.columns=p.columns;
  std::vector<int> kept;std::vector<double> weights;
  for(int id:ids) {if(!std::isfinite(dual[id])) {throw std::runtime_error("nonfinite dual");}if(dual[id]<=0.) {continue;}
    const auto r=pool.row(id);selected.a.insert(selected.a.end(),r.first.begin(),r.first.end());selected.b.push_back(r.second);kept.push_back(id);weights.push_back(dual[id]);
  }
  if(weights.empty() && phase) {return nullptr;}
  const double bound=n::certify(selected,weights,q,phase);
  if(store) {for(int id:kept) {pool.add(id);}}
  return {{"rows",kept},{"weights",weights},{"bound",bound}};
}
Json phase(const n::Problem & p,Pool & pool)
{
  const auto begin=Clock::now();auto r=n::solve(p,{},true);const auto original=r;Json retry=nullptr;
  if(!r.valid) {
    const auto attempted=retry_equilibrated(p,{},true);
    retry={{"valid",attempted.mapped.valid},{"status",attempted.raw.status},{"iterations",attempted.raw.iterations},{"row_scales",attempted.row_scales},{"raw_primal",attempted.raw.primal},{"raw_dual",attempted.raw.dual},{"mapped_dual",attempted.mapped.dual},{"whole_s",attempted.whole_s},{"prepare_s",attempted.raw.prepare_s},{"solve_s",attempted.raw.solve_s},{"certify_s",attempted.raw.certify_s},{"total_s",attempted.raw.total_s}};
    if(attempted.mapped.valid) {r=attempted.mapped;}
  }
  Json out={{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"whole_s",elapsed(begin)},
    {"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s},
    {"numeric_lower",r.valid?Json(r.certified_bound):Json(nullptr)},{"primal",r.primal},{"certificate",nullptr},{"pruned",false},
    {"ranking_valid",original.valid},{"original_status",original.status},{"equilibrated_retry",retry}};
  if(!original.valid) {out["original_failure"]={{"status",original.status},{"primal",original.primal},{"dual",original.dual},{"prepare_s",original.prepare_s},{"solve_s",original.solve_s},{"certify_s",original.certify_s},{"total_s",original.total_s}};}
  if(!r.valid) {out["raw_failure_dual"]=r.dual;return out;}
  for(std::size_t count:{static_cast<std::size_t>(p.columns+1),std::size_t(32),std::size_t(128),p.b.size()}) {
    const auto c=certificate(p,r.dual,{},true,count,pool,false);
    if(!c.is_null() && c["bound"].get<double>()>1e-10) {
      out["certificate"]=certificate(p,r.dual,{},true,count,pool,true);out["pruned"]=true;break;
    }
  }return out;
}
Json support(f::FixedLeaf & leaf,const std::vector<double> & q,Pool & pool)
{
  const auto begin=Clock::now();const auto r=leaf.support(q);const auto & b=r.certificate;
  std::vector<int> ids(b.rows.begin(),b.rows.begin()+b.size);std::vector<double> weights(b.weights.begin(),b.weights.begin()+b.size);
  for(int id:ids) {pool.add(id);}
  Json sparse={{"rows",ids},{"weights",weights},{"bound",b.bound}};
  Json out={{"q",q},{"bound",b.bound},{"certificate",sparse},{"stop",static_cast<int>(r.stop)},{"pivots",r.pivots},
    {"cache_s",r.cache_s},{"basis_s",r.basis_s},{"scan_s",r.scan_s},{"pivot_s",r.pivot_s},{"certify_s",r.certify_s},{"backend_whole_s",r.backend_whole_s},{"total_s",r.total_s},
    {"backend",nullptr}};
  if(r.backend_attempted) {
    auto backend=r.backend;const auto original=backend;Json retry=nullptr;
    if(!backend.valid) {
      const auto attempted=retry_equilibrated(leaf.problem(),q,false);
      retry={{"valid",attempted.mapped.valid},{"status",attempted.raw.status},{"iterations",attempted.raw.iterations},{"row_scales",attempted.row_scales},{"objective_scale",attempted.objective_scale},{"raw_primal",attempted.raw.primal},{"raw_dual",attempted.raw.dual},{"mapped_dual",attempted.mapped.dual},{"whole_s",attempted.whole_s},{"prepare_s",attempted.raw.prepare_s},{"solve_s",attempted.raw.solve_s},{"certify_s",attempted.raw.certify_s},{"total_s",attempted.raw.total_s}};
      if(attempted.mapped.valid) {backend=attempted.mapped;}
    }
    out["backend"]={{"valid",backend.valid},{"status",backend.status},{"iterations",backend.iterations},
      {"prepare_s",backend.prepare_s},{"solve_s",backend.solve_s},{"certify_s",backend.certify_s},{"total_s",backend.total_s},{"equilibrated_retry",retry}};
    if(!original.valid) {out["backend"]["original_failure"]={{"status",original.status},{"primal",original.primal},{"dual",original.dual},{"prepare_s",original.prepare_s},{"solve_s",original.solve_s},{"certify_s",original.certify_s},{"total_s",original.total_s}};}
    if(!backend.valid) {
      out["backend"]["raw_failure_primal"]=backend.primal;out["backend"]["raw_failure_dual"]=backend.dual;
      const auto precise=leaf.support_precise(q);const auto & b=precise.certificate;
      std::vector<int> rows(b.rows.begin(),b.rows.begin()+b.size);std::vector<double> weights(b.weights.begin(),b.weights.begin()+b.size);
      for(int id:rows) {pool.add(id);}
      const Json c={{"rows",rows},{"weights",weights},{"bound",b.bound}};
      out["precision_support"]={{"stop",static_cast<int>(precise.stop)},{"pivots",precise.pivots},{"certificate",c},{"primal",precise.primal},{"max_violation",precise.max_violation},
        {"cache_s",precise.cache_s},{"basis_s",precise.basis_s},{"scan_s",precise.scan_s},{"pivot_s",precise.pivot_s},{"certify_s",precise.certify_s},{"backend_whole_s",precise.backend_whole_s},{"total_s",precise.total_s}};
      const bool resolved=precise.stop==reoptimized_support_offline::Stop::kNumericOptimum;
      out["resolved_by_precision"]=resolved;
      if(resolved && b.bound<out["bound"].get<double>()) {out["bound"]=b.bound;out["certificate"]=c;}
      if(precise.backend_attempted) {out["precision_support"]["backend"]={{"valid",precise.backend.valid},{"status",precise.backend.status},{"primal",precise.backend.primal},{"dual",precise.backend.dual}};}
    }
    else if(backend.certified_bound<b.bound) {
      auto c=certificate(leaf.problem(),backend.dual,q,false,leaf.problem().columns+3,pool,false);
      const std::size_t count=c["bound"].get<double>()<=backend.certified_bound+1e-9?leaf.problem().columns+3:backend.dual.size();
      c=certificate(leaf.problem(),backend.dual,q,false,count,pool,true);
      if(c["bound"].get<double>()<b.bound) {out["bound"]=c["bound"];out["certificate"]=c;}
    }
  }
  out["whole_s"]=elapsed(begin);return out;
}
f::Specification specification(int axis,const History & h,double lower,double upper)
{
  f::Specification s;s.channel=axis;s.first=s.reference=h.front().time;s.offset=h.front().value;
  s.amplitude=axis==2?1.:axis>=4?.35:0.;s.harmonic=s.amplitude>0.;
  s.scale={h.front().epsilon,axis<3?8.:axis==3?4.:3.};
  if(s.harmonic) {
    s.frequency=lower/2.+upper/2.;s.radius=std::max((I(s.frequency)-I(lower)).hi,(I(upper)-I(s.frequency)).hi);
    int exponent;std::frexp(s.radius,&exponent);const double p=std::ldexp(1.,exponent);s.product_factor=s.radius/p;
    s.scale.insert(s.scale.end(),{s.amplitude,s.amplitude,s.amplitude*p,s.amplitude*p,s.radius});
  }return s;
}
Json spec_json(const f::Specification & s)
{return {{"reference",s.reference},{"first",s.first},{"offset",s.offset},{"frequency",s.frequency},{"radius",s.radius},{"amplitude",s.amplitude},{"harmonic",s.harmonic},{"product_factor",s.product_factor},{"scale",s.scale}};}
n::Problem local_faces(const std::array<std::array<double,2>,2> & ranges,double gamma)
{
  n::Problem p;p.columns=7;
  const auto add=[&](const std::array<I,7> & values,I rhs) {
      I error;for(auto x:values) {const double q=x.midpoint();p.a.push_back(q);error=error+I((x-I(q)).magnitude());}p.b.push_back((rhs+error).hi);
    };
  for(int k=0;k<2;++k) {
    const int j=2+k,product=4+k;const I l(ranges[k][0]),u(ranges[k][1]),g(gamma);
    for(int sign:{1,-1}) {std::array<I,7> q{};q[j]=I(sign);add(q,sign==1?u:-l);}
    for(int face=0;face<4;++face) {
      std::array<I,7> q{};I rhs;
      if(face==0) {q[j]=-g;q[product]=I(-1.);q[6]=g*l;rhs=-g*l;}
      if(face==1) {q[j]=g;q[product]=I(-1.);q[6]=g*u;rhs=g*u;}
      if(face==2) {q[j]=g;q[product]=I(1.);q[6]=-g*u;rhs=g*u;}
      if(face==3) {q[j]=-g;q[product]=I(1.);q[6]=-g*l;rhs=-g*l;}
      add(q,rhs);
    }
  }return p;
}
Json nominal(const f::Specification & original,const History & h,double origin,double target)
{
  auto s=original;s.amplitude=0.;s.scale.resize(s.harmonic?4:2);n::Problem p;p.columns=s.scale.size();
  for(const auto & x:h) {
    const auto d=f::basis_direction(s,I(x.time)-I(s.reference),0);const I value=I(x.value)-I(s.offset),error=I(x.epsilon)+I(d.pad);
    p.a.insert(p.a.end(),d.q.begin(),d.q.end());for(double v:d.q) {p.a.push_back(-v);}p.b.push_back((value+error).hi);p.b.push_back((-value+error).hi);
  }
  const auto begin=Clock::now();const auto r=n::solve(p,{},true);
  Json out={{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"whole_s",elapsed(begin)},
    {"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s},{"primal",r.primal}};
  if(!r.valid) {out["raw_failure_dual"]=r.dual;return out;}
  std::array<double,4> c{};for(int i=0;i<p.columns;++i) {c[i]=r.primal[i]*s.scale[i];}
  const double t=origin+.05-s.reference;double value=s.offset+c[0]+c[1]*t;
  if(s.harmonic) {value+=c[2]*std::sin(s.frequency*t)+c[3]*(std::cos(s.frequency*t)-1.);}
  c[0]+=target-value;out["curve"]={{"reference",s.reference},{"offset",s.offset},{"frequency",s.frequency},{"harmonic",s.harmonic},{"coefficients",c}};return out;
}
}
std::string stored_matrix_sha256(const native_support_offline::Problem & p) {return matrix_sha(p);}
Json fit_nominal_curve(const incremental_halfspace_offline::Specification & s,
  const History & h,double origin,double target)
{
  if(h.size()<4 || s.scale.size()!=(s.harmonic?7u:2u) || !std::isfinite(origin) || !std::isfinite(target))
  {throw std::invalid_argument("invalid nominal input");}
  for(std::size_t k=0;k<h.size();++k) {
    if(!std::isfinite(h[k].time) || !std::isfinite(h[k].value) || !std::isfinite(h[k].epsilon) ||
      h[k].epsilon<=0. || h[k].time>origin || (k && h[k].time<=h[k-1].time))
    {throw std::invalid_argument("invalid nominal history");}
  }
  return nominal(s,h,origin,target);
}
struct Builder::State
{
  struct Work {double lower,upper,cap;int depth,parent;std::array<std::array<double,2>,2> ranges;};
  int axis;History h;double origin;std::function<void(const Json &)> emit;
  Clock::time_point started{Clock::now()};bool failed{false},harmonic;double prior_amplitude;
  std::vector<Work> todo;std::array<std::array<double,3>,3> lower,upper;
  Json retained=Json::array(),summary;int nodes{0},pruned{0},phase_failures{0},support_failures{0};
  double best{std::numeric_limits<double>::infinity()};f::Specification chosen;
  State(int channel,const History & input,double time,std::function<void(const Json &)> output)
  :axis(channel),h(input),origin(time),emit(std::move(output)),harmonic(axis==2||axis>=4),prior_amplitude(axis==2?1.:axis>=4?.35:0.)
  {
    if(axis<0||axis>=6||h.size()<4||!std::isfinite(origin)||origin<h.back().time||origin-h.front().time>30.+1e-9||!emit) {throw std::invalid_argument("invalid forest input");}
    for(std::size_t k=0;k<h.size();++k) {const auto & x=h[k];if(!std::isfinite(x.time)||!std::isfinite(x.value)||!std::isfinite(x.epsilon)||x.epsilon<=0.||(k&&x.time<=h[k-1].time)) {throw std::invalid_argument("invalid forest history");}}
    todo.push_back({harmonic?.1:0.,harmonic?3.:0.,prior_amplitude,0,-1,{{{-1.,1.},{-1.,1.}}}});
    for(auto & x:lower) {x.fill(std::numeric_limits<double>::infinity());}for(auto & x:upper) {x.fill(-std::numeric_limits<double>::infinity());}
  }
  void advance()
  {
    if(!todo.empty() && nodes<8191) {
      const auto task=todo.back();todo.pop_back();const int id=nodes++;const auto node_start=Clock::now();auto s=specification(axis,h,task.lower,task.upper);s.amplitude=task.cap;
      const auto inherited=harmonic?local_faces(task.ranges,s.product_factor):n::Problem{2,{}, {}};
      const auto build=Clock::now();f::FixedLeaf leaf(s,h,inherited);const double build_s=elapsed(build);Pool base{leaf.problem(),{}};
      Json record={{"axis",axis},{"id",id},{"parent",task.parent},{"depth",task.depth},{"interval",harmonic?Json::array({task.lower,task.upper}):Json(nullptr)},
        {"spec",spec_json(s)},{"inherited_cap",task.cap},{"inherited_ranges",task.ranges},{"base_extra_a",inherited.a},{"base_extra_b",inherited.b},
        {"base_rows",leaf.problem().b.size()},{"base_matrix_sha256",matrix_sha(leaf.problem())},{"build_s",build_s}};
      record["phase"]=phase(leaf.problem(),base);phase_failures+=!record["phase"]["valid"].get<bool>();
      if(record["phase"]["pruned"].get<bool>()) {record["kind"]="PRUNED";++pruned;record["base_pool"]=base.json();record["whole_s"]=elapsed(node_start);emit(record);return;}
      double largest=0.,epsilon=h.front().epsilon;for(const auto & x:h) {largest=std::max(largest,(I(x.time)-I(s.reference)).magnitude());epsilon=std::min(epsilon,x.epsilon);}
      for(double tau:{.05,.25,1.}) {largest=std::max(largest,(I(origin)+I(tau)-I(s.reference)).magnitude());}
      const double resolution=(I(s.amplitude)*joint_strip_offline::square(I(s.radius))*joint_strip_offline::square(I(largest))/I(2.)).hi;
      std::array<std::array<double,2>,2> ranges{};Json coefficients=Json::array();n::Problem extra;extra.columns=s.scale.size();
      if(harmonic) {
        for(int j=0;j<2;++j) {
          std::array<double,2> limits{};
          for(int k=0;k<2;++k) {std::vector<double> q(7);q[j+2]=k?1.:-1.;auto r=support(leaf,q,base);limits[k]=r["bound"].get<double>();coefficients.push_back(r);if(!r["backend"].is_null() && !r["backend"]["valid"].get<bool>() && !r.value("resolved_by_precision",false)) {++support_failures;}}
          ranges[j]={std::max(-1.,-limits[0]),std::min(1.,limits[1])};
        }
        const bool fallback=ranges[0][0]>ranges[0][1] || ranges[1][0]>ranges[1][1];record["coefficient_contradiction_fallback"]=fallback;
        if(!fallback) {
          const I c(std::max(std::abs(ranges[0][0]),std::abs(ranges[0][1]))),d(std::max(std::abs(ranges[1][0]),std::abs(ranges[1][1])));
          s.amplitude=std::min(s.amplitude,(I(s.scale[2])*joint_strip_offline::root(joint_strip_offline::square(c)+joint_strip_offline::square(d))).hi);extra=local_faces(ranges,s.product_factor);
        }
      }
      record["coefficients"]=coefficients;record["ranges"]=ranges;record["cap"]=s.amplitude;record["extra_a"]=extra.a;record["extra_b"]=extra.b;
      const auto rebuild=Clock::now();f::FixedLeaf refined(s,h,extra);record["refined_build_s"]=elapsed(rebuild);Pool pool{refined.problem(),{}};
      record["refined_rows"]=refined.problem().b.size();record["refined_matrix_sha256"]=matrix_sha(refined.problem());record["refined_phase"]=phase(refined.problem(),pool);phase_failures+=!record["refined_phase"]["valid"].get<bool>();
      if(record["refined_phase"]["pruned"].get<bool>()) {record["kind"]="REFINED_PRUNED";++pruned;}
      else if(harmonic && (I(s.amplitude)*joint_strip_offline::square(I(s.radius))*joint_strip_offline::square(I(largest))/I(2.)).hi>(I(epsilon)/I(64.)).lo && task.depth<15) {
        record["kind"]="SPLIT";record["prior_resolution_upper"]=resolution;
        const auto inherited_ranges=record.value("coefficient_contradiction_fallback",false)?task.ranges:ranges;
        todo.push_back({s.frequency,task.upper,s.amplitude,task.depth+1,id,inherited_ranges});todo.push_back({task.lower,s.frequency,s.amplitude,task.depth+1,id,inherited_ranges});
      }else {
        record["kind"]="RETAINED";record["supports"]=Json::array();
        for(int d=0;d<3;++d) {int k=0;for(double tau:{.05,.25,1.}) {
            const auto direction=refined.direction(origin,tau,d);std::array<double,2> limits;
            for(int sign:{-1,1}) {
              auto q=direction.q;for(double & v:q) {v*=sign;}auto result=support(refined,q,pool);
              result["derivative"]=d;result["tau"]=tau;result["sign"]=sign;result["pad"]=direction.pad;
              if(!result["backend"].is_null() && !result["backend"]["valid"].get<bool>() && !result.value("resolved_by_precision",false)) {++support_failures;}
              limits[sign==1]=(I(result["bound"].get<double>())+I(direction.pad)).hi;record["supports"].push_back(result);
            }
            const I value=I(-limits[0],limits[1])+I(d==0?s.offset:0.);lower[d][k]=std::min(lower[d][k],value.lo);upper[d][k]=std::max(upper[d][k],value.hi);++k;
        }}
        retained.push_back({{"id",id},{"interval",record["interval"]},{"cap",s.amplitude}});
        const auto & p=record["refined_phase"]["primal"];
        const double score=record["refined_phase"]["ranking_valid"].get<bool>()?p.back().get<double>():std::numeric_limits<double>::infinity();
        if(retained.size()==1 || score<best) {chosen=s;best=score;}
      }
      record["base_pool"]=base.json();record["refined_pool"]=pool.json();record["whole_s"]=elapsed(node_start);emit(record);
    } else {
      const bool complete=todo.empty() && !retained.empty();Json result={{"complete",complete},{"axis",axis},{"nodes",nodes},{"pruned",pruned},{"retained",retained},{"remaining_frontier",todo.size()},{"phase_failures",phase_failures},{"support_backend_failures",support_failures},{"H_s",0}};
      if(complete) {
        result["lower"]=lower;result["upper"]=upper;const double target=lower[0][0]/2.+upper[0][0]/2.;result["nominal"]=nominal(chosen,h,origin,target);
        if(result["nominal"]["valid"].get<bool>()) {result["curve"]=result["nominal"]["curve"];}else {result["complete"]=false;}
      }
      result["whole_s"]=elapsed(started);summary=std::move(result);
    }
  }
};
Builder::Builder(int axis,const History & history,double origin,std::function<void(const Json &)> emit)
:state_(std::make_unique<State>(axis,history,origin,std::move(emit))) {}
Builder::~Builder()=default;
bool Builder::done() const {return !state_->summary.is_null();}
const Json & Builder::result() const
{if(!done()) {throw std::logic_error("forest initialization not complete");}return state_->summary;}
bool Builder::step()
{
  if(state_->failed) {throw std::runtime_error("forest builder failed");}if(done()) {return false;}
  try {state_->advance();return true;}catch(...) {state_->failed=true;throw;}
}
Json solve_axis(int axis,const History & h,double origin,const std::function<void(const Json &)> & emit)
{
  Builder builder(axis,h,origin,emit);while(!builder.done()) {builder.step();}return builder.result();
}
}
