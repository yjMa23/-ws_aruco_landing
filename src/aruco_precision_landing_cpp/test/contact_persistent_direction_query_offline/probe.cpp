// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_demand_witness_offline/backend.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include "../contact_joint_dual_lift_offline/wire.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <map>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace persistent=aruco_precision_landing_cpp::persistent_forest_offline;
using aruco_precision_landing_cpp::joint_dual_lift_offline::emit;
namespace
{
Json intervals(const std::vector<Interval> & a) {Json out=Json::array();for(auto v:a) {out.push_back({v.lo,v.hi});}return out;}
Json native(const aruco_precision_landing_cpp::native_support_offline::Result & r)
{return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},{"dual",r.dual},{"bound",r.valid?Json(r.certified_bound):Json(nullptr)},
  {"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s}};}
Json raw(const aruco_precision_landing_cpp::query_slot_offline::Result & r)
{
  const auto & c=r.certificate;const auto & b=r.fallback;
  return {{"upper",r.upper},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},{"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},
    {"sparse_bound",c.bound},{"cached",r.cached},{"used_fallback",r.used_fallback},{"backend_attempted",b.backend_attempted},{"used_backend",b.used_backend},
    {"backend_basis_prepared",r.backend_basis_prepared},{"new_rows_checked",r.new_rows_checked},{"total_s",r.total_s},
    {"check_s",r.check_s},{"certify_s",r.certify_s},{"retighten_s",r.retighten_s},
    {"fallback",{{"stop",static_cast<int>(b.stop)},{"pivots",b.pivots},{"clipped",b.clipped},{"primal",b.primal},{"max_violation",std::isfinite(b.max_violation)?Json(b.max_violation):Json(nullptr)},{"total_s",b.total_s}}},
    {"backend",b.backend_attempted?native(b.backend):Json(nullptr)}};
}
Json events(const std::vector<Visit> & values)
{Json out=Json::array();for(const auto & v:values) {out.push_back({{"leaf",v.leaf},{"family",v.family},{"before",v.before},{"weights",v.weights},{"point_interval",intervals(v.point)}});}return out;}
}
/** @brief 真实原因果前缀形成持久状态后唯一新方向必要筛选；不授源或控制资格。 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();int group=0;
  try {
    if(argc!=3) {throw std::runtime_error("OBSERVATIONS_AND_DIRECTIONS_REQUIRED");}std::ifstream input(argv[1]),observations(argv[2]);Json data,frames;input>>data;observations>>frames;
    if(frames.size()!=194||data.at("models").size()!=275) {throw std::runtime_error("ORIGINAL_INPUT_COVERAGE");}
    std::map<std::pair<int,int>,int> identity;std::vector<Model> models(275);std::vector<bool> captured(275,false);
    for(const auto & x:data.at("models")) {const int id=x.at("id");if(x.contains("problem")||id<0||id>=275||!identity.emplace(std::make_pair(x.at("axis").get<int>(),x.at("leaf").get<int>()),id).second) {throw std::runtime_error("NO_ARCHIVED_PROBLEM_OR_DUPLICATE_MODEL");}}
    int current_id=-1;double observed_clock=0.;std::array<persistent::History,6> history;std::array<std::unique_ptr<persistent::Axis>,6> axes;
    aruco_precision_landing_cpp::native_continuous_offline::Envelope envelope;
    for(int id=0;id<194;++id) {
      const auto source_start=Clock::now();const auto & f=frames.at(id);current_id=id;observed_clock=f.at("time");const double observed=observed_clock;
      if(f.at("id")!=id||f.at("episode")!=0||f.at("tick")!=id||observed!=1000.+id*.05||f.at("recapture")!=0) {throw std::runtime_error("ORIGINAL_CAUSAL_IDENTITY");}
      if(f.at("available").get<int>()==1) {for(int j=0;j<6;++j) {const aruco_precision_landing_cpp::incremental_halfspace_offline::Measurement x{observed,f.at("values").at(j),f.at("errors").at(j)};history[j].push_back(x);if(axes[j]) {axes[j]->append(x);}}}
      if(id==100) {for(int j=0;j<6;++j) {axes[j]=std::make_unique<persistent::Axis>(j,history[j],observed,[&](Json e) {e["episode"]=0;e["frame_id"]=current_id;e["tick"]=current_id;e["observed_clock"]=observed_clock;e["axis_generation"]=0;emit({{"record","prefix_event"},{"value",e}});},true,true,[&](const persistent::ProposalView & v) {
        if(current_id!=193||v.coefficients) {return;}const int target=identity.at({v.axis,v.leaf});if(captured[target]||!v.queries_accepted) {throw std::runtime_error("CURRENT_MODEL_COVERAGE_OR_FAILURE");}
        models[target]={target,v.axis,v.revision,v.problem};captured[target]=true;
        const auto & s=v.spec;emit({{"record","live_model"},{"id",target},{"axis",v.axis},{"leaf",v.leaf},{"revision",v.revision},{"samples",v.samples},{"observed",v.observed},
          {"problem",{{"columns",v.problem.columns},{"a",v.problem.a},{"b",v.problem.b}}},
          {"spec",{{"first",s.first},{"reference",s.reference},{"offset",s.offset},{"amplitude",s.amplitude},{"frequency",s.frequency},{"radius",s.radius},{"harmonic",s.harmonic},{"product_factor",s.product_factor},{"scale",s.scale}}}});
      });}}
      Json predictions=Json::array();bool ready=id>=100;const bool proof=id==100||id==193;
      if(id>=100) {for(auto & a:axes) {auto p=a->predict(observed,proof,true);ready&=p.at("complete").get<bool>();predictions.push_back(std::move(p));}}
      Json continuous=nullptr;if(ready) {continuous=persistent::continuous_snapshot(predictions,observed,envelope,proof);}
      emit({{"record","prefix_frame"},{"id",id},{"origin",observed},{"ready",ready},{"axes",predictions},{"continuous",continuous},{"H_s",0},{"source_gate_pass",false}});
      emit({{"record","prefix_timing"},{"id",id},{"through_flush_s",std::chrono::duration<double>(Clock::now()-source_start).count()},{"H_s",0}});
    }
    if(std::count(captured.begin(),captured.end(),true)!=275) {throw std::runtime_error("ALL_REAL_CURRENT_MODELS_REQUIRED");}
    const double prefix_s=std::chrono::duration<double>(Clock::now()-start).count();
    const auto begin=Clock::now();Backend backend(models,[&](int leaf,const std::vector<double> & q) {
      const auto & x=data.at("models").at(leaf);const auto & m=models.at(leaf);
      const auto actual=axes.at(m.axis)->support_current(x.at("leaf"),171,m.revision,data.at("observed"),data.at("now"),m.problem,q);
      return ExistingUpper{actual.raw,actual.numeric,actual.initial_rows,actual.physical_rows};
    });Frame frame;frame.synchronize(data.at("generation"),data.at("observed"),data.at("now"),data.at("deadline"),models);
    double math_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();const auto watchdog=Clock::now()+std::chrono::seconds(1);
    int uppers=0,lowers=0,phases=0,natives=0,obligations=0,factorizations=0,trials=0;std::size_t emitted=0;bool tight=true;
    for(const auto & g:data.at("groups")) {std::vector<Query> queries;std::map<int,std::vector<double>> directions;
      for(const auto & x:g.at("queries")) {const auto c=x.at("constant_interval");auto q=x.at("q").get<std::vector<double>>();queries.push_back({x.at("leaf"),x.at("revision"),q,{c.at(0).get<double>(),c.at(1).get<double>()}});
        if(!directions.emplace(x.at("leaf").get<int>(),q).second) {throw std::runtime_error("DUPLICATE_LEAF");}}
      const auto result=frame.solve(group,queries,[&](int leaf) {
        const auto u=backend.upper(leaf,directions.at(leaf),watchdog);++uppers;natives+=u.raw.fallback.backend_attempted;
        emit({{"record","upper"},{"group",group},{"leaf",leaf},{"q",directions.at(leaf)},{"revision",models[leaf].revision},{"admitted",u.oracle.admitted},{"reason",u.reason},
          {"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"initial_rows",u.initial_rows},{"physical_rows",u.physical_rows},{"raw",raw(u.raw)},{"total_s",u.total_s}});return u.oracle;
      },data.at("now"),watchdog,[&](int leaf) {
        const auto l=backend.lower(leaf,directions.at(leaf),watchdog);++lowers;phases+=l.phase_called;natives+=l.phase_called;const auto & w=l.witness;
        emit({{"record","lower"},{"group",group},{"leaf",leaf},{"q",directions.at(leaf)},{"revision",models[leaf].revision},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
          {"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},
          {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});return l.point;
      });
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      Json proofs=Json::array();for(const auto & p:result.proofs) {proofs.push_back({{"leaf",p.leaf},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"residual",intervals(p.residual)},{"upper",p.upper}});}
      emit({{"record","group"},{"id",group},{"axis",g.at("axis")},{"context",g.at("context")},{"cohort",g.at("cohort")},{"families_added",families},{"visits",events(result.visits)},
        {"lower_requests",events(result.lower_requests)},{"proofs",proofs},{"lower",result.lower},{"lower_group",result.lower_group},{"lower_leaf",result.lower_leaf},{"upper",result.upper},{"tight",result.tight},
        {"math_ms",result.math_ms},{"factorizations",result.factorizations},{"trials",result.trials}});
      ++group;obligations+=queries.size();math_ms+=result.math_ms;factorizations+=result.factorizations;trials+=result.trials;tight&=result.tight;if(!tight) {break;}
    }
    const double kernel_ms=math_ms;math_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    emit({{"record","summary"},{"models",models.size()},{"groups",group},{"obligations",obligations},{"upper_calls",uppers},{"lower_calls",lowers},{"phases",phases},{"native_calls",natives},{"factorizations",factorizations},{"trials",trials},
      {"math_ms",math_ms},{"kernel_ms",kernel_ms},{"prefix_s",prefix_s},{"tight",tight},{"source_gate_pass",false},{"full_offline_goal_pass",false},{"elapsed_before_summary_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}});return tight?0:1;
  }catch(const std::exception & e) {std::cerr<<Json{{"group",group},{"reason",e.what()}}.dump()<<'\n';return 1;}
}
