// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "chord.hpp"
#include "../contact_demand_witness_offline/backend.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <fstream>
#include <iostream>
#include <map>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace c=aruco_precision_landing_cpp::continuous_row_chord_offline;
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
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
namespace
{
c::Specification spec(const Json & m)
{
  const auto & j=m.at("spec");c::Specification s;s.channel=m.at("axis");s.harmonic=j.at("harmonic");s.first=j.at("first");s.reference=j.at("reference");s.offset=j.at("offset");s.amplitude=j.at("amplitude");s.frequency=j.at("frequency");s.radius=j.at("radius");s.product_factor=j.at("product_factor");s.scale=j.at("scale").get<std::vector<double>>();return s;
}
Json cell_json(const n::Cell & cell,double budget)
{
  Json error=Json::array();for(const auto & axis:cell.error) {Json row=Json::array();for(auto x:axis) {row.push_back({x.lo,x.hi});}error.push_back(row);}
  return {{"start",cell.left},{"end",cell.right},{"axis_error",error},{"balls",cell.balls},{"ideal_gap_budget_m",budget}};
}
}
/**
 * @brief 原完整z类的固定未来闭cell试验，所有现场发现/严格点/弦/比较/必要输出付费。
 * @param argv 唯一白名单输入文件，含原P/spec/旧参考，无旧point/λ。
 * @return 全数学和本cell改善门通过为0，否则1；失败前缀/计时保留，无控制或GT副作用。
 * @note 仅静态开发；临界时钟从DOM解析后至必要输出flush，外层另计完整启动/解析/退出。
 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();auto core=start;int group=0;aruco_precision_landing_cpp::prediction_journal_offline::Writer writer(std::cout,true);
  try {
    if(argc!=2) {throw std::invalid_argument("one input required");}std::ifstream in(argv[1]);Json data;in>>data;core=Clock::now();const auto watchdog=core+std::chrono::seconds(1);
    const double origin=data.at("origin"),a=data.at("a"),b=data.at("b");if(origin!=1009.65 || a!=.155 || b!=.160 || data.at("models").size()!=94) {throw std::invalid_argument("fixed complete case required");}
    const auto mean=data.at("reference_axes").at(2).at("curve").at("mean_pva").get<std::array<double,3>>();
    std::vector<Model> models;std::vector<c::Specification> specs;
    for(const auto & m:data.at("models")) {const auto & v=m.at("problem");if(m.at("axis")!=2 || m.at("samples")!=171 || m.at("observed")!=origin) {throw std::invalid_argument("current identity");}
      models.push_back({m.at("id"),m.at("axis"),m.at("revision"),{v.at("columns"),v.at("a").get<std::vector<double>>(),v.at("b").get<std::vector<double>>()}});specs.push_back(spec(m));}
    Backend backend(models);Frame frame;frame.synchronize(1,origin,origin,origin+.05,models);std::map<std::pair<int,int>,std::vector<Interval>> points;
    std::array<std::vector<double>,4> highs;std::array<double,2> continuous_lower{};continuous_lower.fill(-std::numeric_limits<double>::infinity());
    int upper_count=0,lower_count=0,native_count=0,phase_count=0;std::size_t emitted=0;
    for(double tau:{a,b}) {for(int sign:{-1,1}) {std::vector<Query> queries;Json metadata=Json::array();
      for(std::size_t i=0;i<models.size();++i) {const auto & s=specs[i];auto d=aruco_precision_landing_cpp::incremental_halfspace_offline::basis_direction(s,Interval(origin)+Interval(tau)-Interval(s.reference),0);
        const double pad=(Interval(d.pad)+Interval(2e-10)).hi;for(auto & q:d.q) {q*=sign;}const auto constant=Interval(pad)+Interval(sign)*(Interval(s.offset)-n::quadratic_reference(mean,0,Interval(tau)));
        queries.push_back({static_cast<int>(i),models[i].revision,d.q,constant});metadata.push_back({{"leaf",i},{"id",models[i].id},{"revision",models[i].revision},{"q",d.q},{"pad",pad},{"constant_interval",{constant.lo,constant.hi}}});}
      writer.write({{"record","directions"},{"group",group},{"axis",2},{"tau",tau},{"sign",sign},{"derivative",0},{"queries",metadata}});
      const auto r=frame.solve(group,queries,[&](int leaf) {
        const auto u=backend.upper(leaf,queries.at(leaf).q,watchdog);++upper_count;native_count+=u.raw.fallback.backend_attempted;
        writer.write({{"record","upper"},{"group",group},{"leaf",leaf},{"revision",models[leaf].revision},{"q",queries.at(leaf).q},{"admitted",u.oracle.admitted},{"reason",u.reason},
          {"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"raw",raw(u.raw)},{"total_s",u.total_s}});return u.oracle;
      },origin,watchdog,[&](int leaf) {
        const auto l=backend.lower(leaf,queries.at(leaf).q,watchdog);++lower_count;phase_count+=l.phase_called;native_count+=l.phase_called;const auto & w=l.witness;
        writer.write({{"record","lower"},{"group",group},{"leaf",leaf},{"revision",models[leaf].revision},{"q",queries.at(leaf).q},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
          {"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},
          {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});points[{group,leaf}]=l.point;return l.point;
      });
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      Json proofs=Json::array();highs[group].resize(models.size());for(const auto & proof:r.proofs) {highs[group][proof.leaf]=proof.upper;proofs.push_back({{"leaf",proof.leaf},{"family",proof.family},{"rows",proof.rows},{"weights",proof.weights},{"residual",intervals(proof.residual)},{"upper",proof.upper}});}
      const auto & s=specs.at(r.lower_leaf);const auto & point=points.at({r.lower_group,r.lower_leaf});const Interval elapsed=Interval(origin)+Interval(tau)-Interval(s.reference);const auto q=c::analytic(s,elapsed,0);
      Interval value=Interval(sign)*(Interval(s.offset)-n::quadratic_reference(mean,0,Interval(tau)))+c::remainder(s,elapsed)+Interval(2e-10);
      for(std::size_t k=0;k<q.size();++k) {value=value+Interval(sign)*q[k]*point[k];}continuous_lower[sign==1]=std::max(continuous_lower[sign==1],value.lo);
      writer.write({{"record","group"},{"id",group},{"axis",2},{"tau",tau},{"sign",sign},{"families_added",families},{"visits",events(r.visits)},{"lower_requests",events(r.lower_requests)},
        {"proofs",proofs},{"upper",r.upper},{"lower",r.lower},{"lower_group",r.lower_group},{"lower_leaf",r.lower_leaf},{"analytic_lower_interval",{value.lo,value.hi}},{"tight",r.tight},
        {"math_ms",r.math_ms},{"factorizations",r.factorizations},{"trials",r.trials}});++group;if(!r.tight) {throw std::runtime_error("ENDPOINT_NOT_TIGHT");}
    }}
    std::array<double,2> continuous_upper{};continuous_upper.fill(-std::numeric_limits<double>::infinity());
    for(std::size_t i=0;i<models.size();++i) {const double M=c::curvature(specs[i],Interval(origin)+Interval(a,b)-Interval(specs[i].reference),mean[2]);std::array<double,2> u;
      for(int sign=0;sign<2;++sign) {u[sign]=c::maximum(highs[sign][i],highs[sign+2][i],M,Interval(b)-Interval(a));continuous_upper[sign]=std::max(continuous_upper[sign],u[sign]);}
      writer.write({{"record","chord"},{"leaf",i},{"id",models[i].id},{"revision",models[i].revision},{"curvature",M},{"upper",u}});}
    const n::Envelope envelope;const auto baseline=p::continuous_snapshot(data.at("reference_axes"),origin,envelope,true);const auto & old=baseline.at("cells").at(31);n::Cell cell{};cell.left=a;cell.right=b;
    for(int j=0;j<6;++j) {for(int d=0;d<3;++d) {cell.error[j][d]=Interval(old.at("axis_error").at(j).at(d).at(0).get<double>(),old.at("axis_error").at(j).at(d).at(1).get<double>());}}
    cell.error[2][0]=Interval(-continuous_upper[0],continuous_upper[1]);n::state_error_balls(cell,baseline.at("rate").at(0),baseline.at("rate").at(1));std::array<Interval,3> angles;
    for(int j=0;j<3;++j) {const auto & axis=data.at("reference_axes").at(j+3);angles[j]=n::quadratic_reference(axis.at("curve").at("mean_pva").get<std::array<double,3>>(),0,Interval(origin)+Interval(a,b)-Interval(axis.at("current_time").get<double>()))+Interval(-2e-10,2e-10);}
    const double budget=p::ideal_gap_budget(angles,cell),old_budget=old.at("ideal_gap_budget_m");std::array<double,2> gaps;for(int j=0;j<2;++j) {gaps[j]=continuous_upper[j]-continuous_lower[j];}
    const bool math_ok=gaps[0]>=0.&&gaps[1]>=0.&&gaps[0]<=50e-6&&gaps[1]<=50e-6,improved=budget<.005&&old_budget-budget>=.0005;
    writer.write({{"record","comparison"},{"baseline",baseline},{"new_cell",cell_json(cell,budget)},{"upper",continuous_upper},{"lower",continuous_lower},{"gaps",gaps},{"math_gate",math_ok},{"improvement_gate",improved}});
    writer.write({{"record","summary"},{"groups",group},{"obligations",4*models.size()},{"chord_obligations",2*models.size()},{"upper_calls",upper_count},{"lower_calls",lower_count},{"native_calls",native_count},{"phases",phase_count},
      {"math_gate",math_ok},{"improvement_gate",improved},{"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}},true);
    const auto end=Clock::now();std::cerr<<Json{{"record","timing"},{"dom_ms",std::chrono::duration<double,std::milli>(core-start).count()},{"core_inclusive_ms",std::chrono::duration<double,std::milli>(end-core).count()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(end-start).count()}}.dump()<<'\n';return math_ok&&improved?0:1;
  }catch(const std::exception & e) {writer.write({{"record","failure"},{"group",group},{"reason",e.what()},{"source_gate_pass",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
