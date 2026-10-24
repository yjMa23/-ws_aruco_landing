// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "merge.hpp"
#include "../contact_demand_witness_offline/backend.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <ctime>
#include <unistd.h>
#ifdef ARUCO_OWNER_JOURNAL
#include "../contact_owned_journal_offline/transport.hpp"
#endif
namespace o=aruco_precision_landing_cpp::owned_source_offline;
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace d=aruco_precision_landing_cpp::demand_witness_offline;
using Json=o::Json;
namespace
{
std::int64_t now() {timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t)!=0) {throw std::runtime_error("clock failed");}return t.tv_sec*1000000000LL+t.tv_nsec;}
#ifdef ARUCO_OWNER_JOURNAL
void emit(Json value,bool flush=false)
{
  static aruco_precision_landing_cpp::prediction_journal_offline::Writer writer(std::cout,true);
  // 保留原拥有的记录直至编码成功；拒绝物理非有限时仍保存原JSON发布语义的失败前缀。
  try {writer.write(aruco_precision_landing_cpp::owned_journal_offline::pack(value),flush);}
  catch(const std::exception & e) {writer.write({{"record","owner_transport_rejected"},{"reason",e.what()},{"original",value},{"source_gate_pass",false}},true);throw;}
}
#else
void emit(const Json & value,bool flush=false) {std::cout<<value.dump()<<'\n';if(flush) {std::cout.flush();}if(!std::cout.good()) {throw std::runtime_error("output failed");}}
#endif
Json intervals(const std::vector<d::Interval> & a) {Json out=Json::array();for(const auto & x:a) {out.push_back({x.lo,x.hi});}return out;}
Json spec(const aruco_precision_landing_cpp::incremental_halfspace_offline::Specification & s)
{return {{"first",s.first},{"reference",s.reference},{"offset",s.offset},{"amplitude",s.amplitude},{"frequency",s.frequency},{"radius",s.radius},{"harmonic",s.harmonic},{"product_factor",s.product_factor},{"scale",s.scale}};}
Json native(const aruco_precision_landing_cpp::native_support_offline::Result & r)
{return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},{"dual",r.dual},{"bound",r.valid?Json(r.certified_bound):Json(nullptr)},{"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s}};}
Json raw(const aruco_precision_landing_cpp::query_slot_offline::Result & r)
{
  const auto & c=r.certificate;const auto & f=r.fallback;
  return {{"upper",r.upper},{"sparse_bound",c.bound},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},{"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},
    {"cached",r.cached},{"used_fallback",r.used_fallback},{"backend_attempted",f.backend_attempted},{"used_backend",f.used_backend},{"backend_basis_prepared",r.backend_basis_prepared},{"new_rows_checked",r.new_rows_checked},{"total_s",r.total_s},
    {"fallback",{{"stop",static_cast<int>(f.stop)},{"pivots",f.pivots},{"primal",f.primal},{"max_violation",std::isfinite(f.max_violation)?Json(f.max_violation):Json(nullptr)},{"total_s",f.total_s}}},{"backend",f.backend_attempted?native(f.backend):Json(nullptr)}};
}
struct UpperLog {int group,leaf;std::vector<double> q;d::Upper value;};
struct LowerLog {int group,leaf;std::vector<double> q;d::Lower value;};
}
/** @brief 单进程单原生线程拥有一个轴的一个分区，所有历史更新按原顺序，绝不产生命令。 */
int main(int argc,char ** argv)
{
  int id=-1,generation=0;std::unique_ptr<p::Axis> axis;
  try {
    if(argc!=5) {throw std::invalid_argument("AXIS_OWNER_COUNT_DIRECTIONS_REQUIRED");}const int channel=std::stoi(argv[1]),owner=std::stoi(argv[2]),count=std::stoi(argv[3]);
    if(channel<0||channel>=6) {throw std::invalid_argument("axis");}Json directions;std::ifstream input(argv[4]);input>>directions;
    std::map<int,int> identity;for(const auto & m:directions.at("models")) {if(m.at("axis")==channel) {identity.emplace(m.at("leaf").get<int>(),m.at("id").get<int>());}}
    emit({{"record","owner_boot"},{"axis",channel},{"owner",owner},{"count",count},{"pid",getpid()},{"completed_ns",now()},{"H_s",0}},true);
    p::History history;Json current;std::vector<Json> specifications;std::vector<d::Model> models;std::map<int,int> model_index;std::int64_t scheduled=0;double observed=0.;
    std::string line;
    while(std::getline(std::cin,line)) {
      const auto received=now();const Json packet=Json::parse(line);
      if(packet.at("record")=="frame") {
        const auto & f=packet.at("frame");const int next=f.at("id");observed=f.at("time");scheduled=packet.at("scheduled_ns");
        if(next!=id+1||next>250||f.at("episode")!=0||f.at("tick")!=next||observed!=1000.+next*.05||received<scheduled) {throw std::invalid_argument("causal frame identity");}id=next;
        const bool available=f.at("available").get<int>()==1;
        if(f.at("recapture")==1&&channel==3) {if(!available) {throw std::invalid_argument("recapture without observation");}axis.reset();history.clear();++generation;}
        if(available) {const aruco_precision_landing_cpp::incremental_halfspace_offline::Measurement x{observed,f.at("values").at(channel),f.at("errors").at(channel)};history.push_back(x);if(axis) {axis->append(x);}}
        if(id>=100&&!axis&&history.size()>=4) {
          axis=std::make_unique<p::Axis>(channel,history,observed,[&](Json e){e["episode"]=0;e["frame_id"]=id;e["tick"]=id;e["observed_clock"]=observed;e["axis_generation"]=generation;emit({{"record","event"},{"value",e}});},true,true,[&](const p::ProposalView & v) {
            if(id!=193||v.coefficients) {return;}const int global=identity.at(v.leaf);if(!v.queries_accepted||model_index.count(global)) {throw std::runtime_error("model query failure or duplicate");}
            model_index[global]=models.size();models.push_back({global,channel,v.revision,v.problem});specifications.push_back(spec(v.spec));
          },true,p::Ownership{owner,count,static_cast<std::uint64_t>(generation)});
          while(!axis->initialized()) {const auto start=now();axis->initialize_step();emit({{"record","initialization_step"},{"id",id},{"start_ns",start},{"completed_ns",now()},{"generation",generation}},true);}
        }
        Json value={{"complete",false},{"owner_complete",false},{"reason",id<100?"WAIT_HISTORY":"YAW_REACQUIRE"},{"H_s",0}};
        if(axis) {value=axis->predict(observed,id==100,true);}
        current=value;Json hashes=Json::array();if(id==193) {for(const auto & m:models) {hashes.push_back({{"id",m.id},{"revision",m.revision},{"hash",o::fingerprint(m.problem)},{"spec",specifications.at(model_index.at(m.id))}});}}
        emit({{"record","owner_frame"},{"id",id},{"axis",channel},{"owner",owner},{"count",count},{"generation",generation},{"scheduled_ns",scheduled},{"received_ns",received},{"computed_ns",now()},{"value",value},{"models",hashes},{"source_gate_pass",false}},true);
        continue;
      }
      if(packet.at("record")!="query"||id!=193||!axis) {throw std::invalid_argument("query request state");}
      const auto started=now();const auto target=scheduled+50000000LL;const auto deadline=d::Clock::now()+std::chrono::nanoseconds(target-now());
      std::vector<UpperLog> uppers;std::vector<LowerLog> lowers;Json groups=Json::array(),added=Json::array();std::vector<int> group_map;std::size_t family_cursor=0;bool success=false;std::string reason;double query_kernel_ms=0.;
      try {
        if(!current.value("owner_complete",false)) {throw std::runtime_error("current owner not ready");}
        const auto assigned=current.at("assigned").get<std::vector<int>>();
        for(const auto & m:directions.at("models")) {if(m.at("axis")==channel&&std::binary_search(assigned.begin(),assigned.end(),m.at("leaf").get<int>())&&!model_index.count(m.at("id").get<int>())) {throw std::runtime_error("required owned model missing");}}
        d::Backend backend(models,[&](int local,const std::vector<double> & q) {const auto & m=models.at(local);const auto & meta=directions.at("models").at(m.id);const double at=observed+(now()-scheduled)/1e9;const auto r=axis->support_current(meta.at("leaf"),history.size(),m.revision,observed,at,m.problem,q);return d::ExistingUpper{r.raw,r.numeric,r.initial_rows,r.physical_rows};});
        d::Frame frame;frame.synchronize(1,observed,observed+(now()-scheduled)/1e9,observed+.05,models);int local_group=0,global_group=0;
        for(const auto & g:directions.at("groups")) {
          std::vector<d::Query> queries;std::map<int,std::vector<double>> vectors;
          for(const auto & q:g.at("queries")) {const int global=q.at("leaf");const auto found=model_index.find(global);if(found==model_index.end()) {continue;}const int local=found->second;const auto & c=q.at("constant_interval");auto v=q.at("q").get<std::vector<double>>();queries.push_back({local,q.at("revision"),v,{c.at(0).get<double>(),c.at(1).get<double>()}});vectors.emplace(local,std::move(v));}
          if(queries.empty()) {++global_group;continue;}group_map.push_back(global_group);
          const auto result=frame.solve(local_group,queries,[&](int leaf){auto u=backend.upper(leaf,vectors.at(leaf),deadline);auto oracle=u.oracle;uppers.push_back({global_group,leaf,vectors.at(leaf),std::move(u)});return oracle;},observed+(now()-scheduled)/1e9,deadline,
            [&](int leaf){auto l=backend.lower(leaf,vectors.at(leaf),deadline);auto point=l.point;lowers.push_back({global_group,leaf,vectors.at(leaf),std::move(l)});return point;});
          Json proofs=Json::array();for(const auto & p:result.proofs) {proofs.push_back({{"leaf",models.at(p.leaf).id},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"residual",intervals(p.residual)},{"upper",p.upper}});}
          Json witnesses=Json::array();for(const auto & x:lowers) {if(x.group!=global_group) {continue;}const auto & w=x.value.witness;witnesses.push_back({{"leaf",models.at(x.leaf).id},{"point_interval",intervals(x.value.point)},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"phase_called",x.value.phase_called},{"phase_valid",x.value.phase.valid},{"phase_status",x.value.phase.status}});}
          for(;family_cursor<frame.families().size();++family_cursor) {const auto & f=frame.families()[family_cursor];added.push_back({{"id",family_cursor},{"axis",f.axis},{"columns",f.columns},{"rows",f.ids},{"original_rows",f.rows},{"source_group",f.source_group<0?-1:group_map.at(f.source_group)},{"source_leaf",f.source_leaf<0?-1:models.at(f.source_leaf).id}});}
          groups.push_back({{"id",global_group},{"proofs",proofs},{"witnesses",witnesses},{"lower",result.lower},{"upper",result.upper},{"lower_group",result.lower_group<0?-1:group_map.at(result.lower_group)},{"lower_leaf",result.lower_leaf<0?-1:models.at(result.lower_leaf).id},{"tight",result.tight},{"math_ms",result.math_ms}});query_kernel_ms+=result.math_ms;
          if(!result.tight) {throw std::runtime_error("non-tight local cohort");}++local_group;++global_group;
        }success=true;reason="COMPLETE";
      }catch(const std::exception & e) {reason=e.what();}
      emit({{"record","owner_query_done"},{"id",193},{"axis",channel},{"owner",owner},{"count",count},{"generation",generation},{"started_ns",started},{"computed_ns",now()},{"complete",success},{"reason",reason},{"groups",groups},{"families",added},{"kernel_ms",query_kernel_ms},{"source_gate_pass",false}},true);
      const auto audit_start=now();
      for(const auto & x:uppers) {const auto & u=x.value;emit({{"record","upper_audit"},{"group",x.group},{"leaf",models.at(x.leaf).id},{"q",x.q},{"admitted",u.oracle.admitted},{"reason",u.reason},{"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"initial_rows",u.initial_rows},{"physical_rows",u.physical_rows},{"raw",raw(u.raw)},{"total_s",u.total_s}});}
      for(const auto & x:lowers) {const auto & l=x.value;const auto & w=l.witness;emit({{"record","lower_audit"},{"group",x.group},{"leaf",models.at(x.leaf).id},{"q",x.q},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},{"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}},{"total_s",l.total_s}});}
      emit({{"record","audit_complete"},{"id",193},{"started_ns",audit_start},{"completed_ns",now()}},true);
    }
    if(id!=250) {throw std::runtime_error("incomplete original251");}emit({{"record","worker_summary"},{"frames",251},{"axis",channel},{"owner",owner},{"generation",generation},{"H_s",0},{"source_gate_pass",false}},true);
  }catch(const std::exception & e) {emit({{"record","worker_exception"},{"id",id},{"reason",e.what()},{"H_s",0}},true);return 1;}
}
