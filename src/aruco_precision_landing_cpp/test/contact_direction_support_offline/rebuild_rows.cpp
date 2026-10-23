// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_incremental_halfspace_offline/fixed_leaf.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
namespace j=aruco_precision_landing_cpp::joint_strip_offline;
using Json=nlohmann::json;
using Key=std::tuple<int,int,int,int>;
using HistoryKey=std::tuple<int,int,int>;
using Clock=std::chrono::steady_clock;

namespace
{
void require(bool value,const std::string & message)
{if(!value) {throw std::runtime_error(message);}}
double elapsed(Clock::time_point t)
{return std::chrono::duration<double>(Clock::now()-t).count();}
bool bits(double a,double b) {return std::memcmp(&a,&b,sizeof(double))==0;}
void bit_equal(double a,double b,const std::string & message)
{require(std::isfinite(a) && std::isfinite(b) && bits(a,b),message);}
void bit_equal(const std::vector<double> & a,const std::vector<double> & b,const std::string & message)
{require(a.size()==b.size(),message+" shape");for(std::size_t i=0;i<a.size();++i) {bit_equal(a[i],b[i],message+" element "+std::to_string(i));}}
std::string matrix_sha(const n::Problem & p)
{
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> c(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  unsigned char digest[EVP_MAX_MD_SIZE];unsigned int size=0;
  require(c && EVP_DigestInit_ex(c.get(),EVP_sha256(),nullptr)==1 &&
    EVP_DigestUpdate(c.get(),p.a.data(),p.a.size()*sizeof(double))==1 &&
    EVP_DigestUpdate(c.get(),p.b.data(),p.b.size()*sizeof(double))==1 &&
    EVP_DigestFinal_ex(c.get(),digest,&size)==1,"matrix digest failed");
  std::ostringstream out;for(unsigned int i=0;i<size;++i) {out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(digest[i]);}return out.str();
}
f::Specification specification(const Json & s,int axis)
{
  f::Specification out;out.channel=axis;out.first=s.at("first");out.reference=s.at("reference");
  out.offset=s.at("offset");out.amplitude=s.at("amplitude");out.frequency=s.at("frequency");
  out.radius=s.at("radius");out.product_factor=s.at("product_factor");out.harmonic=s.at("harmonic");
  out.scale=s.at("scale").get<std::vector<double>>();return out;
}
void box(n::Problem & p)
{for(int k=0;k<p.columns;++k) {for(int sign:{1,-1}) {for(int l=0;l<p.columns;++l) {p.a.push_back(l==k?sign:0.);}p.b.push_back(1.);}}}
Key key(const Json & e)
{
  const Key k{e.at("episode"),e.at("axis"),e.at("axis_generation"),e.at("leaf")};
  require(std::get<0>(k)>=0 && std::get<1>(k)>=0 && std::get<1>(k)<6 && std::get<2>(k)>=0 && std::get<3>(k)>=0,"invalid context identity");return k;
}
Json identity(const Key & k)
{return Json::array({std::get<0>(k),std::get<1>(k),std::get<2>(k),std::get<3>(k)});}
struct State
{
  f::Specification spec;
  Json spec_json,interval,initial_ranges,extra_a,extra_b,products=nullptr,pending_products=nullptr;
  n::Problem problem;
  std::vector<double> row_caps;
  std::map<int,int> published;
  std::size_t initial_samples{0},initial_rows{0};
  int revision{0},product_start{-1},final_index{-1};
  bool boxed{false},pending_rhs{false};
};
using Observer=std::function<void(const std::string &,const Json &,const n::Problem &,
  const std::vector<f::Measurement> &,const std::string &,std::size_t)>;

/**
 * @brief 按原因果观测和逐次RHS区间运算恢复完整物理行，逐bit核对已发表行。
 * @param frames 原194帧观测数组；stdin为同一前缀原JSONL证明日志。
 * @param observer 可选只读快照接收器，在base/refined及消费事件的RHS变化前读取完整行；
 * 默认空，不改变旧CLI输出，接收器异常使重建失败，不允许继续输出伪完整数据。
 * @return 仅全部版本与275最终活叶一致后输出完整矩阵；错误抛异常并保留日志前缀。
 * @note 不求解新目标，不读取GT，不注册源或发布控制命令。
 */
void rebuild(const Json & frames,const Observer & observer={})
{
  const auto started=Clock::now();require(frames.is_array() && frames.size()==194,"original 194 frames required");
  std::map<Key,State> states;std::map<HistoryKey,std::vector<f::Measurement>> histories;
  std::array<int,6> generation{};int current_frame=-1,current_episode=-1,closed_frames=0;
  std::size_t records=0,checked=0,rhs_versions=0,changed_rows=0,bootstrap_models=0,proofs=0;
  bool summary=false;Json final_frame;
  auto advance=[&](int target) {
    require(target>=current_frame && target<194,"backward/future frame");
    while(current_frame<target) {
      const auto & x=frames.at(++current_frame);const int episode=x.at("episode"),tick=x.at("tick");
      require(x.at("id")==current_frame && episode==0 && tick==current_frame,"original frame identity");
      const double time=x.at("time");require(std::isfinite(time) && time>=1000. && time<=1030.,"invalid observation clock");
      if(current_frame) {require(time>frames.at(current_frame-1).at("time").get<double>(),"noncausal observation clock");}
      if(episode!=current_episode) {current_episode=episode;generation.fill(0);}
      const int available=x.at("available"),recapture=x.at("recapture");
      require((available==0 || available==1) && (recapture==0 || recapture==1) && (!recapture || available),"invalid availability/recapture");
      if(recapture) {++generation[3];}
      require(x.at("values").size()==6 && x.at("errors").size()==6,"invalid observation shape");
      if(!available) {continue;}
      for(int axis=0;axis<6;++axis) {
        const f::Measurement measurement{time,x.at("values").at(axis),x.at("errors").at(axis)};
        require(std::isfinite(measurement.value) && std::isfinite(measurement.epsilon) && measurement.epsilon>0.,"invalid observation value");
        auto & h=histories[{episode,axis,generation[axis]}];h.push_back(measurement);
        for(auto & entry:states) {
          const auto & k=entry.first;if(std::get<0>(k)!=episode || std::get<1>(k)!=axis || std::get<2>(k)!=generation[axis]) {continue;}
          auto & s=entry.second;require(s.boxed && !s.pending_rhs,"append before stable box or pending RHS");
          const auto d=f::basis_direction(s.spec,j::Interval(time)-j::Interval(s.spec.reference),0);
          const j::Interval value=j::Interval(measurement.value)-j::Interval(s.spec.offset),error=j::Interval(measurement.epsilon)+j::Interval(d.pad);
          s.problem.a.insert(s.problem.a.end(),d.q.begin(),d.q.end());for(double v:d.q) {s.problem.a.push_back(-v);}
          s.problem.b.push_back((value+error).hi);s.problem.b.push_back((-value+error).hi);s.row_caps.push_back(s.spec.amplitude);
        }
      }
    }
  };
  auto pool=[&](const Json & rows,const n::Problem & p) {
    std::set<int> seen;for(const auto & row:rows) {
      const int id=row.at("id");require(id>=0 && static_cast<std::size_t>(id)<p.b.size() && seen.insert(id).second,"missing/duplicate row");
      bit_equal(row.at("b").get<double>(),p.b[id],"published RHS differs row "+std::to_string(id));
      if(row.contains("a")) {bit_equal(row.at("a").get<std::vector<double>>(),std::vector<double>(p.a.begin()+id*p.columns,p.a.begin()+(id+1)*p.columns),"published A differs row "+std::to_string(id));}
      ++checked;
    }
  };
  auto check_pool=[&](const Json & e,State & s) {
    require(s.boxed && !s.pending_rhs && e.at("row_pool_incremental")==true && e.at("rhs_revision")==s.revision,"pool version mismatch");
    require(e.at("spec")==s.spec_json && e.at("interval")==s.interval && e.at("initial_samples")==s.initial_samples && e.at("initial_rows")==s.initial_rows,"pool coordinates mismatch");
    require(e.at("extra_a")==s.extra_a && e.at("extra_b")==s.extra_b && e.at("samples")==s.row_caps.size(),"pool history/extra mismatch");
    bit_equal(e.at("row_caps").get<std::vector<double>>(),s.row_caps,"row cap version mismatch");
    if(s.product_start>=0) {require(e.at("product_bounds")==s.products,"product version mismatch");}
    pool(e.at("row_pool"),s.problem);
    for(const auto & row:e.at("row_pool")) {
      const int id=row.at("id");auto found=s.published.find(id);
      if(row.contains("a")) {require(found==s.published.end(),"duplicate A publication");}
      else {require(found!=s.published.end() && found->second<s.revision,"RHS refresh without prior older row");}
      s.published[id]=s.revision;
    }
    auto consumed=[&](const Json & rows) {for(int id:rows.get<std::vector<int>>()) {const auto found=s.published.find(id);require(found!=s.published.end() && found->second==s.revision,"consumed row missing or stale");}};
    for(const auto & support:e.at("supports")) {consumed(support.at("rows"));}
    if(e.contains("phase") && !e.at("phase").at("certificate").is_null()) {consumed(e.at("phase").at("certificate").at("rows"));}
  };
  std::string line;
  while(std::getline(std::cin,line)) {
    require(!summary,"trailing record after summary");const auto e=Json::parse(line);++records;const std::string kind=e.at("record");
    if(e.contains("frame_id")) {
      const int id=e.at("frame_id");require(id==closed_frames,"event outside current frame");advance(id);
      const auto & x=frames.at(id);require(e.at("episode")==x.at("episode") && e.at("tick")==x.at("tick"),"event frame identity");
      bit_equal(e.at("observed_clock").get<double>(),x.at("time").get<double>(),"event observed clock mismatch");
      const int axis=e.at("axis");require(axis>=0 && axis<6 && e.at("axis_generation")==generation[axis],"event generation mismatch");
    }
    if(kind=="bootstrap_node") {
      const int axis=e.at("axis"),ep=e.at("episode"),gen=e.at("axis_generation");const auto & h=histories.at({ep,axis,gen});
      auto spec=specification(e.at("spec"),axis);n::Problem extra{static_cast<int>(spec.scale.size()),e.at("base_extra_a").get<std::vector<double>>(),e.at("base_extra_b").get<std::vector<double>>()};
      const f::FixedLeaf base(spec,h,extra);require(e.at("base_rows")==base.problem().b.size() && e.at("base_matrix_sha256")==matrix_sha(base.problem()),"bootstrap base matrix mismatch");
      if(observer) {observer("bootstrap_base",e,base.problem(),h,line,records);}
      auto augmented=base.problem();box(augmented);pool(e.at("base_pool"),augmented);++bootstrap_models;
      if(e.at("kind")=="PRUNED") {continue;}
      spec.amplitude=e.at("cap");extra.a=e.at("extra_a").get<std::vector<double>>();extra.b=e.at("extra_b").get<std::vector<double>>();
      const f::FixedLeaf refined(spec,h,extra);require(e.at("refined_rows")==refined.problem().b.size() && e.at("refined_matrix_sha256")==matrix_sha(refined.problem()),"bootstrap refined matrix mismatch");
      if(observer) {observer("bootstrap_refined",e,refined.problem(),h,line,records);}
      augmented=refined.problem();box(augmented);pool(e.at("refined_pool"),augmented);
      if(e.at("kind")!="RETAINED") {continue;}
      State s;s.spec=spec;s.spec_json=e.at("spec");s.spec_json["amplitude"]=spec.amplitude;s.interval=e.at("interval");s.initial_ranges=e.at("ranges");
      s.extra_a=e.at("extra_a");s.extra_b=e.at("extra_b");s.problem=refined.problem();s.initial_rows=s.problem.b.size();s.initial_samples=h.size();s.row_caps.assign(h.size(),spec.amplitude);
      if(!spec.harmonic) {box(s.problem);s.boxed=true;}
      const Key k{ep,axis,gen,e.at("id")};require(states.emplace(k,std::move(s)).second,"duplicate retained context");
    } else if(kind=="product_bounds_initialized") {
      auto & s=states.at(key(e));require(!s.boxed && s.spec.harmonic && s.revision==0 && e.at("old_initial_rows")==s.initial_rows && e.at("initial_rows")==s.initial_rows+4 && e.at("initial_samples")==s.initial_samples && e.at("ranges")==s.initial_ranges,"product initialization identity");
      const auto a=e.at("extra_a").get<std::vector<double>>(),b=e.at("extra_b").get<std::vector<double>>();const auto olda=s.extra_a.get<std::vector<double>>(),oldb=s.extra_b.get<std::vector<double>>();
      require(a.size()==olda.size()+4*s.problem.columns && b.size()==oldb.size()+4,"product initialization shape");
      bit_equal(std::vector<double>(a.begin(),a.begin()+olda.size()),olda,"initial extra A changed");bit_equal(std::vector<double>(b.begin(),b.begin()+oldb.size()),oldb,"initial extra b changed");
      s.product_start=s.initial_rows;s.problem.a.insert(s.problem.a.end(),a.begin()+olda.size(),a.end());s.problem.b.insert(s.problem.b.end(),b.begin()+oldb.size(),b.end());
      s.initial_rows+=4;s.extra_a=e.at("extra_a");s.extra_b=e.at("extra_b");s.products=e.at("product_bounds");box(s.problem);s.boxed=true;
    } else if(kind=="rhs_event") {
      auto & s=states.at(key(e));require(s.pending_rhs && e.at("previous_revision")==s.revision && e.at("rhs_revision")==s.revision+1 && e.at("samples")==s.row_caps.size(),"RHS revision discontinuity");
      bit_equal(e.at("new_cap").get<double>(),s.spec.amplitude,"RHS cap mismatch");
      const auto & h=histories.at({std::get<0>(key(e)),std::get<1>(key(e)),std::get<2>(key(e))});
      const std::size_t prior=s.initial_rows-2*s.initial_samples-s.extra_b.size();std::size_t changed=0;
      for(std::size_t k=0;k<h.size();++k) {
        require(s.row_caps[k]>=s.spec.amplitude,"nonmonotone cap");
        // 必须复现每次已向外舍入的减法；最终cap一次重建会改变原binary64 RHS。
        const j::Interval difference=(j::Interval(s.row_caps[k])-j::Interval(s.spec.amplitude))*j::square(j::Interval(s.spec.radius))*j::square(j::Interval(h[k].time)-j::Interval(s.spec.reference))/j::Interval(2.);
        const std::size_t first=k<s.initial_samples?prior+2*k:s.initial_rows+2*s.problem.columns+2*(k-s.initial_samples);
        for(int sign=0;sign<2;++sign) {double & b=s.problem.b[first+sign];const double upper=std::min(b,(j::Interval(b)-difference).hi);if(upper<b) {b=upper;++changed;}}
        s.row_caps[k]=s.spec.amplitude;
      }
      if(s.product_start>=0) {
        require(e.at("product_bounds")==s.pending_products,"RHS pending product mismatch");
        for(int k=0;k<2;++k) {for(int sign=0;sign<2;++sign) {double & b=s.problem.b[s.product_start+2*k+sign];const double next=s.pending_products.at(k);require(next<=b,"nonmonotone product");if(next<b) {b=next;++changed;}}}
        s.products=s.pending_products;s.pending_products=nullptr;
      }
      require(e.at("changed_rows")==changed,"RHS changed-row count differs");s.pending_rhs=false;++s.revision;++rhs_versions;changed_rows+=changed;
    } else if(e.contains("row_pool")) {
      auto & s=states.at(key(e));check_pool(e,s);
      if(observer) {observer(kind,e,s.problem,histories.at({std::get<0>(key(e)),std::get<1>(key(e)),std::get<2>(key(e))}),line,records);}
      if(kind=="cap_event" || kind=="product_support_event") {
        bit_equal(e.at("old_cap").get<double>(),s.spec.amplitude,"previous cap mismatch");const double next=e.at("new_cap");require(std::isfinite(next) && next>=0. && next<=s.spec.amplitude,"invalid cap update");
        s.spec.amplitude=next;s.spec_json["amplitude"]=next;s.pending_rhs=true;if(s.product_start>=0) {s.pending_products=e.at("new_product_bounds");}
      }
      if(kind=="current_query_proof" && e.at("frame_id")==193) {require(s.final_index<0,"duplicate final model");s.final_index=proofs++;}
    } else if(kind=="frame") {
      const int id=e.at("id");require(id==closed_frames,"frame record order");advance(id);const auto & x=frames.at(id);
      require(e.at("episode")==x.at("episode") && e.at("tick")==x.at("tick") && e.at("available").get<bool>()==(x.at("available").get<int>()==1) && e.at("recapture").get<bool>()==(x.at("recapture").get<int>()==1) && e.at("generation")==generation,"frame metadata mismatch");
      bit_equal(e.at("origin").get<double>(),x.at("time").get<double>(),"frame origin mismatch");
      for(int axis=0;axis<6;++axis) {require(e.at("samples").at(axis)==histories[{current_episode,axis,generation[axis]}].size(),"frame history mismatch");}
      final_frame=e;++closed_frames;
    } else if(kind=="summary") {require(e.at("frames")==194 && closed_frames==194,"incomplete summary");summary=true;}
  }
  require(summary && proofs==275 && final_frame.at("ready")==true && final_frame.at("proof_snapshot")==true,"incomplete final 275-model proof");
  std::set<Key> expected;for(int axis=0;axis<6;++axis) {for(const auto & leaf:final_frame.at("axes").at(axis).at("retained")) {expected.emplace(0,axis,generation[axis],leaf.at("id"));}}
  require(expected.size()==275,"final retained model count differs");
  const double construct_s=elapsed(started);
  for(const auto & entry:states) {
    const auto & k=entry.first;const auto & s=entry.second;if(s.final_index<0) {require(!expected.count(k),"missing final model proof");continue;}
    require(expected.erase(k)==1 && s.boxed && !s.pending_rhs,"unfinalized model");
    require(s.problem.b.size()==s.initial_rows+2*s.problem.columns+2*(s.row_caps.size()-s.initial_samples),"final full row count mismatch");
    std::cout<<Json{{"record","model"},{"index",s.final_index},{"key",identity(k)},{"frame_id",193},{"rhs_revision",s.revision},{"spec",s.spec_json},{"interval",s.interval},{"initial_ranges",s.initial_ranges},{"initial_samples",s.initial_samples},{"initial_rows",s.initial_rows},{"samples",s.row_caps.size()},{"row_caps",s.row_caps},{"extra_a",s.extra_a},{"extra_b",s.extra_b},{"product_bounds",s.products},{"product_start",s.product_start},{"matrix_sha256",matrix_sha(s.problem)},{"problem",{{"columns",s.problem.columns},{"a",s.problem.a},{"b",s.problem.b}}}}.dump()<<'\n';
  }
  require(expected.empty(),"missing final live model");
  std::cout<<Json{{"record","rebuild_summary"},{"frames",closed_frames},{"records",records},{"models",proofs},{"bootstrap_models",bootstrap_models},{"rows_checked",checked},{"rhs_versions",rhs_versions},{"changed_rows",changed_rows},{"construct_s",construct_s},{"through_model_encoding_s",elapsed(started)},{"H_s",0},{"full_source_gate_pass",false}}.dump()<<'\n';std::cout.flush();
}

bool admissible(const n::Result & r)
{return r.valid && r.status==0 && std::all_of(r.dual.begin(),r.dual.end(),[](double x) {return std::isfinite(x) && x>=0.;});}

/** @brief 逐JSONL请求原样调用固定原生LP；保留原始结果，负dual不授予有效证书。 */
void solve()
{
  std::string line;while(std::getline(std::cin,line)) {
    const auto start=Clock::now();const auto request=Json::parse(line);const auto & p=request.at("problem");
    const n::Problem problem{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};
    const auto q=request.at("q").get<std::vector<double>>();const auto r=n::solve(problem,q,false);
    std::size_t negative=0;bool finite=true;for(double x:r.dual) {negative+=x<0.;finite&=std::isfinite(x);}
    const bool nonnegative=finite && negative==0,valid=admissible(r);
    Json result={{"valid",valid},{"native_valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},{"dual",r.dual},{"raw_dual_nonnegative",nonnegative},{"negative_dual_count",negative},{"certified_bound",valid?Json(r.certified_bound):Json(nullptr)},{"raw_native_bound",r.valid?Json(r.certified_bound):Json(nullptr)},{"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s},{"request_through_result_s",elapsed(start)}};
    std::cout<<Json{{"input",request},{"result",result}}.dump()<<'\n';std::cout.flush();
  }
}
void self_test()
{
  n::Result r;r.valid=true;r.status=0;r.dual={0.,1.};require(admissible(r),"valid dual rejected");
  r.dual={-std::numeric_limits<double>::denorm_min()};require(!admissible(r),"negative dual admitted");
  r.dual={std::numeric_limits<double>::quiet_NaN()};require(!admissible(r),"nonfinite dual admitted");
  r.dual={1.};r.status=1;require(!admissible(r),"failed solver admitted");
  r.status=0;r.valid=false;require(!admissible(r),"invalid native result admitted");
  std::cout<<Json{{"admission_checks",5},{"pass",true}}.dump()<<'\n';
}
}

int main(int argc,char ** argv)
{
  try {
    if(argc==2 && std::string(argv[1])=="--solve") {solve();}
    else if(argc==2 && std::string(argv[1])=="--self-test") {self_test();}
    else if(argc==3 && std::string(argv[1])=="--rebuild") {std::ifstream stream(argv[2]);require(static_cast<bool>(stream),"frames file unavailable");Json frames;stream>>frames;rebuild(frames);}
    else {throw std::invalid_argument("usage: rebuild_rows --rebuild FRAMES_JSON < JOURNAL_JSONL | --solve < REQUEST_JSONL");}
    require(static_cast<bool>(std::cout),"output stream failed");
  } catch(const std::exception & e) {std::cerr<<Json{{"record","exception"},{"message",e.what()}}.dump()<<'\n';return 1;}
  return 0;
}
