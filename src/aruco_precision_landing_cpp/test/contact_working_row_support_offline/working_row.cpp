// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_native_forest_offline/forest.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <functional>
#include <iostream>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#ifdef WORKING_ROW_TEST
#include <gtest/gtest.h>
#endif

namespace working_row
{
using Json=nlohmann::json;
namespace n=aruco_precision_landing_cpp::native_support_offline;
namespace forest=aruco_precision_landing_cpp::native_forest_offline;
using I=aruco_precision_landing_cpp::joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
using Solver=std::function<n::Result(const n::Problem &,const std::vector<double> &)>;
constexpr double tolerance=1e-9;
const std::array<int,6> matrices{0,1,78,96,107,268},leaves{0,0,157,0,27,166},revisions{0,0,59,0,72,21},queries{550,552,706,742,764,1086};
const std::array<std::string,6> hashes{
  "8c9122df95e514c3ea5d0815998d8025eda4aa4438497e59167b8b4a47df2550",
  "acf39853fc205018a2a00bb2dcc4cafda268d95062eadf59dce281edcaee9d45",
  "2582bc9cc19c480d8bde386d7395703a0fcffaa02dc8f25171084b89e8d01eb9",
  "62de3087ad253800ae9f0fe6bc5844241edb23f1187f7c3c7c7e18db468f9bea",
  "64003f167dfca687085a9595466f4b73b1e515465b7a01f4d0e3b5d8931eadc4",
  "d3251f24008c9434a5e718e4030d40b35e4b42337ab438e7e1acacd47b65d746"};
void require(bool condition,const char * reason) {if(!condition) {throw std::invalid_argument(reason);}}
double seconds(Clock::time_point begin) {return std::chrono::duration<double>(Clock::now()-begin).count();}
bool finite(const std::vector<double> & values) {return std::all_of(values.begin(),values.end(),[](double x) {return std::isfinite(x);});}
void finite_json(const Json & value)
{
  if(value.is_number()) {require(std::isfinite(value.get<double>()),"NONFINITE_INPUT");}
  if(value.is_structured()) {for(const auto & item:value) {finite_json(item);}}
}
void keys(const Json & value,std::initializer_list<const char *> names)
{
  require(value.is_object() && value.size()==names.size(),"SCHEMA_KEYS");
  for(const auto * name:names) {require(value.contains(name),"SCHEMA_KEYS");}
}
Json number(double value)
{
  if(std::isfinite(value)) {return value;}
  return std::isnan(value)?Json("NaN"):Json(value>0?"+Infinity":"-Infinity");
}
Json vector_json(const std::vector<double> & values) {Json out=Json::array();for(double x:values) {out.push_back(number(x));}return out;}
Json raw_json(const n::Result & r)
{
  return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",vector_json(r.primal)},{"dual",vector_json(r.dual)},
    {"certified_bound",number(r.certified_bound)},{"prepare_s",number(r.prepare_s)},{"solve_s",number(r.solve_s)},{"certify_s",number(r.certify_s)},{"total_s",number(r.total_s)}};
}
std::vector<int> base_rows(int n)
{
  std::vector<int> rows;
  if(n==7) {for(int i=0;i<12;++i) {rows.push_back(i);}for(int i=198;i<228;++i) {rows.push_back(i);}rows.push_back(382);rows.push_back(383);}
  else {for(int i=186;i<190;++i) {rows.push_back(i);}rows.push_back(344);rows.push_back(345);}
  return rows;
}
int integer(const Json & value,int lower,int upper)
{
  require(value.is_number_integer(),"INTEGER_TYPE");
  if(value.is_number_unsigned()) {const auto v=value.get<std::uint64_t>();require(v>=static_cast<std::uint64_t>(lower) && v<=static_cast<std::uint64_t>(upper),"INTEGER_RANGE");return static_cast<int>(v);}
  const auto v=value.get<std::int64_t>();require(v>=lower && v<=upper,"INTEGER_RANGE");return static_cast<int>(v);
}
std::vector<double> numeric_vector(const Json & value)
{
  require(value.is_array(),"NUMERIC_VECTOR_SHAPE");std::vector<double> out;
  for(const auto & item:value) {require(item.is_number(),"NUMERIC_VECTOR_TYPE");const double v=item.get<double>();require(std::isfinite(v),"NONFINITE_INPUT");out.push_back(v);}return out;
}
std::vector<int> row_ids(const Json & value,int m)
{
  require(value.is_array(),"ROW_IDS_SHAPE");std::vector<int> rows;int previous=-1;
  for(const auto & item:value) {const int i=integer(item,0,m-1);require(i>previous,"ROW_ID_ORDER_RANGE");rows.push_back(i);previous=i;}
  return rows;
}
/** @brief 校验固定六方向的身份及因果时钟；不读取旧解或评测下界。
 * @param x 输入记录。@param axis 本进程预期轴序号。@throws std::invalid_argument 身份、时钟或顺序不符。
 */
void identity(const Json & x,int axis)
{
  require(axis>=0 && axis<6,"EXCESS_QUERY");
  integer(x.at("id"),axis,axis);integer(x.at("matrix"),matrices[axis],matrices[axis]);integer(x.at("original_query_id"),queries[axis],queries[axis]);
  require(x.at("key").is_array() && x.at("key").size()==4,"MODEL_KEY_SHAPE");const std::array<int,4> key{0,axis,0,leaves[axis]};for(int j=0;j<4;++j) {integer(x.at("key")[j],key[j],key[j]);}
  integer(x.at("frame_id"),193,193);integer(x.at("rhs_revision"),revisions[axis],revisions[axis]);
  for(const char * name:{"observed_clock","query_time","time","origin","current_time"}) {require(x.at(name)==1009.65,"STALE_OR_CLOCK_IDENTITY");}
  require(x.at("spec").at("first")==1000. && x.at("spec").at("reference")==1000.,"MODEL_REFERENCE");
  require(x.at("curve").at("kind")=="current_state_taylor" && x.at("curve").at("reference")==1009.65,"MEAN_REFERENCE");
  for(const char * name:{"leaf","axis","derivative","sign","tau_index"}) {integer(x.at("context").at(name),0,1000);}
  require(x.at("context")==Json({{"leaf",matrices[axis]},{"axis",axis},{"derivative",0},{"sign",1},{"tau_index",1},{"tau",.16}}),"DIRECTION_CONTEXT");
}
struct Input {n::Problem problem;std::vector<double> q;std::vector<int> seed;};
/** @brief 逐字绑定完整矩阵、固定稳定行和已证方向；返回仅含本次求解所需的数据。
 * @param x 不含旧乘子/下界的固定输入。@param axis 预期轴序号。
 * @return 完整问题、新方向和升序种子。@throws std::invalid_argument 非有限、版本、矩阵或行身份非法。
 */
Input validate(const Json & x,int axis)
{
  keys(x,{"id","matrix","key","frame_id","rhs_revision","observed_clock","query_time","time","spec","matrix_sha256","problem","seed_rows","q","context","original_query_id","origin","current_time","curve","direction","controls","objective_pad","additive","seed_receipt"});
  finite_json(x);identity(x,axis);keys(x.at("problem"),{"columns","a","b"});
  Input out;auto & p=out.problem;p.columns=integer(x.at("problem").at("columns"),1,7);p.a=numeric_vector(x.at("problem").at("a"));p.b=numeric_vector(x.at("problem").at("b"));out.q=numeric_vector(x.at("q"));
  const int n=axis==2 || axis>=4?7:2,m=n==7?384:346;
  require(p.columns==n && p.b.size()==static_cast<std::size_t>(m) && p.a.size()==static_cast<std::size_t>(m*n) && out.q.size()==static_cast<std::size_t>(n),"COMPLETE_PROBLEM_SHAPE");
  require(x.at("matrix_sha256")==hashes[axis] && forest::stored_matrix_sha256(p)==hashes[axis],"COMPLETE_MATRIX_SHA");
  keys(x.at("spec"),{"first","reference","offset","amplitude","frequency","radius","harmonic","product_factor","scale"});
  keys(x.at("curve"),{"kind","reference","mean_pva"});
  keys(x.at("direction"),{"absolute_time","additive","basis_pad","basis_q","coefficient_intervals","coefficient_rounding_pad","elapsed","frequency_pad","kernel_only_s","mean_interval","model_elapsed","q","query_pad","signed_offset_minus_mean"});
  require(x.at("spec").at("scale").size()==static_cast<std::size_t>(n) && x.at("spec").at("harmonic")== (n==7) && x.at("curve").at("mean_pva").size()==3,"SPEC_COORDINATES");
  require(x.at("direction").at("q")==x.at("q") && x.at("objective_pad")==0. && x.at("additive")==x.at("direction").at("additive"),"DIRECTION_LINK");
  Json controls=Json::array();for(double q:out.q) {controls.push_back({q,q});}require(x.at("controls")==controls,"DIRECTION_CONTROLS");
  const auto & receipt=x.at("seed_receipt");keys(receipt,{"source_record","source_path","source_line","source_literal_sha256","base_rows","current_support_rows","provenance_id"});
  require(receipt.at("source_record")=="current_query_proof" && receipt.at("source_path")=="build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz" && integer(receipt.at("provenance_id"),axis,axis)==axis,"SEED_SOURCE_IDENTITY");
  require(integer(receipt.at("source_line"),1,std::numeric_limits<int>::max())>0 && receipt.at("source_literal_sha256").is_string() && receipt.at("source_literal_sha256").get<std::string>().size()==64,"SEED_SOURCE_RECEIPT");
  const auto base=base_rows(n);require(row_ids(receipt.at("base_rows"),m)==base,"FIXED_BASE_ROWS");
  auto current=row_ids(receipt.at("current_support_rows"),m);require(!current.empty(),"MISSING_CURRENT_ROWS");
  std::set<int> expected(base.begin(),base.end());expected.insert(current.begin(),current.end());out.seed=row_ids(x.at("seed_rows"),m);
  require(out.seed==std::vector<int>(expected.begin(),expected.end()),"SEED_UNION_IDENTITY");return out;
}
n::Problem select(const n::Problem & p,const std::vector<int> & rows)
{
  n::Problem out;out.columns=p.columns;for(int i:rows) {out.a.insert(out.a.end(),p.a.begin()+i*p.columns,p.a.begin()+(i+1)*p.columns);out.b.push_back(p.b[i]);}return out;
}
/** @brief 对原始求解输出应用非负门、全部完整行及unitbox数值门，再计算无截负支持上界。
 * @param full 完整当前A/b。@param q 新方向。@param rows 受限行到稳定完整行的映射。@param raw 未修改的后端结果。
 * @return 所有拒绝原因、全行数值残差、完整乘子映射及可消费上界；数值目标不作为认证下界。
 */
Json inspect(const n::Problem & full,const std::vector<double> & q,const std::vector<int> & rows,const n::Result & raw)
{
  Json out={{"pass",false},{"reason",""},{"numeric_checked",false},{"raw_nonnegative",false},{"max_full_violation",nullptr},{"max_box_violation",nullptr},{"numeric_objective",nullptr},{"mapped_dual",nullptr},{"bound",nullptr}};
  if(raw.dual.size()==rows.size()) {std::vector<double> mapped(full.b.size());for(std::size_t k=0;k<rows.size();++k) {mapped[rows[k]]=raw.dual[k];}out["mapped_dual"]=vector_json(mapped);}
  if(raw.primal.size()==static_cast<std::size_t>(full.columns) && finite(raw.primal)) {
    double full_violation=0.,box_violation=0.,objective=0.;
    for(std::size_t i=0;i<full.b.size();++i) {double v=-full.b[i];for(int j=0;j<full.columns;++j) {v+=full.a[i*full.columns+j]*raw.primal[j];}if(!std::isfinite(v)) {full_violation=v;break;}full_violation=std::max(full_violation,v);}
    for(int j=0;j<full.columns;++j) {box_violation=std::max(box_violation,std::abs(raw.primal[j])-1.);objective+=q[j]*raw.primal[j];}
    out["numeric_checked"]=true;out["max_full_violation"]=number(full_violation);out["max_box_violation"]=number(box_violation);out["numeric_objective"]=number(objective);
  }
  out["raw_nonnegative"]=raw.dual.size()==rows.size() && finite(raw.dual) && std::all_of(raw.dual.begin(),raw.dual.end(),[](double v) {return v>=0.;});
  const auto reject=[&](const char * why) {out["reason"]=why;return out;};
  if(raw.status!=0) {return reject("SOLVER_STATUS");}
  if(raw.primal.size()!=static_cast<std::size_t>(full.columns) || raw.dual.size()!=rows.size()) {return reject("SOLVER_SHAPE");}
  if(!finite(raw.primal) || !finite(raw.dual)) {return reject("SOLVER_NONFINITE");}
  if(!out["raw_nonnegative"].get<bool>()) {return reject("NEGATIVE_RAW_DUAL");}
  if(!raw.valid || !std::isfinite(raw.certified_bound) || raw.iterations<0 || raw.iterations>100) {return reject("SOLVER_INVALID");}
  if(!out["max_full_violation"].is_number() || !out["max_box_violation"].is_number() || !out["numeric_objective"].is_number()) {return reject("NUMERIC_NONFINITE");}
  if(out["max_full_violation"].get<double>()>tolerance) {return reject("FULL_ROW_VIOLATION");}
  if(out["max_box_violation"].get<double>()>tolerance) {return reject("UNITBOX_VIOLATION");}
  // 不调用旧certify的截负路径；在原单位盒上补偿所有方向残差。
  I rhs;std::vector<I> columns(full.columns);
  for(std::size_t k=0;k<rows.size();++k) {const int i=rows[k];const I w(raw.dual[k]);rhs=rhs+I(full.b[i])*w;for(int j=0;j<full.columns;++j) {columns[j]=columns[j]+I(full.a[i*full.columns+j])*w;}}
  I bound=rhs;for(int j=0;j<full.columns;++j) {bound=bound+I((I(q[j])-columns[j]).magnitude());}
  if(!std::isfinite(bound.hi)) {return reject("CERTIFICATE_NONFINITE");}
  out["pass"]=true;out["reason"]="ACCEPTED";out["bound"]=bound.hi;return out;
}
/** @brief 一次受限发现失败后只做一次现场完整回退，全部原始结果保留。
 * @param p 完整当前问题。@param q 新方向。@param seed 固定稳定行。@param work true为受限模式。
 * @param solve 原ROBUST100/1e-9后端（测试可注入合成结果）。@return 尝试列表及最终接纳结果，无源或控制资格。
 */
Json solve_query(const n::Problem & p,const std::vector<double> & q,const std::vector<int> & seed,bool work,const Solver & solve)
{
  Json out={{"attempts",Json::array()},{"selected_attempt",nullptr},{"valid",false},{"bound",nullptr},{"mapped_dual",nullptr},{"primal",nullptr},{"fallback_used",false}};
  std::vector<int> all(p.b.size());std::iota(all.begin(),all.end(),0);
  for(int k=0;k<(work?2:1);++k) {
    const auto & rows=work && k==0?seed:all;const auto started=Clock::now();n::Problem subset;const n::Problem * selected=&p;
    if(work && k==0) {subset=select(p,rows);selected=&subset;}const double build_s=seconds(started);const auto before=Clock::now();
    Json attempt={{"kind",work?(k==0?"subset":"fallback"):"full"},{"problem_rows",rows},{"raw",nullptr},{"exception",nullptr},{"runtime",nullptr}};
    try {const auto raw=solve(*selected,q);attempt["raw"]=raw_json(raw);const double call_s=seconds(before);const auto checking=Clock::now();attempt["runtime"]=inspect(p,q,rows,raw);attempt["stage_s"]={{"build",build_s},{"solver_call",call_s},{"full_check_certificate",seconds(checking)},{"total",seconds(started)}};}
    catch(const std::exception & e) {attempt["exception"]=e.what();attempt["runtime"]={{"pass",false},{"reason","SOLVER_EXCEPTION"},{"numeric_checked",false},{"raw_nonnegative",false},{"max_full_violation",nullptr},{"max_box_violation",nullptr},{"numeric_objective",nullptr},{"mapped_dual",nullptr},{"bound",nullptr}};attempt["stage_s"]={{"build",build_s},{"solver_call",seconds(before)},{"full_check_certificate",0.},{"total",seconds(started)}};}
    out["attempts"].push_back(attempt);if(k==1) {out["fallback_used"]=true;}
    if(attempt["runtime"]["pass"].get<bool>()) {out["selected_attempt"]=k;out["valid"]=true;out["bound"]=attempt["runtime"]["bound"];out["mapped_dual"]=attempt["runtime"]["mapped_dual"];out["primal"]=attempt["raw"]["primal"];break;}
  }return out;
}
#ifndef WORKING_ROW_TEST
int main_program(int argc,char ** argv)
{
  const auto process_started=Clock::now();int count=0,accepted=0,fallbacks=0;bool work=false;
  try {
    require(argc==2,"USE_WORK_OR_FULL");const std::string mode(argv[1]);require(mode=="--work" || mode=="--full","USE_WORK_OR_FULL");work=mode=="--work";
    require(std::fegetround()==FE_TONEAREST,"NEAREST_ROUNDING_REQUIRED");std::string line;
    while(true) {
      const auto query_started=Clock::now();if(!std::getline(std::cin,line)) {break;}require(count<6,"EXCESS_QUERY");
      const auto parse_started=Clock::now();const auto input=Json::parse(line);const double parse_s=seconds(parse_started);const auto validation_started=Clock::now();const auto data=validate(input,count);const double validation_s=seconds(validation_started);const auto solving=Clock::now();
      auto result=solve_query(data.problem,data.q,data.seed,work,[](const n::Problem & p,const std::vector<double> & q) {return n::solve(p,q,false);});
      const double query_solve_s=seconds(solving);result["record"]="working_row_result";result["id"]=count;result["mode"]=work?"work":"full";result["input"]=input;result["seed_rows"]=data.seed;
      result["upper"]=result["valid"].get<bool>()?Json((I(result["bound"].get<double>())+I(input.at("additive")[1].get<double>())).hi):Json(nullptr);
      result["H_s"]=0;result["source_gate_pass"]=false;result["full_offline_goal_pass"]=false;result["adoptable"]=false;
      const auto encoding=Clock::now();const auto encoded=result.dump();const double encode_s=seconds(encoding);const auto writing=Clock::now();std::cout<<encoded<<'\n'<<std::flush;require(std::cout.good(),"OUTPUT_FAILURE");const double flush_s=seconds(writing),wall=seconds(query_started);
      const Json timing={{"record","working_row_timing"},{"id",count},{"parse_s",parse_s},{"validation_s",validation_s},{"query_solve_s",query_solve_s},{"result_encode_s",encode_s},{"result_write_flush_s",flush_s},{"query_through_result_flush_s",wall},{"deadline_s",.05},{"over_deadline",wall>.05},{"adoptable",false},{"H_s",0}};
      std::cout<<timing.dump()<<'\n'<<std::flush;require(std::cout.good(),"OUTPUT_FAILURE");++count;accepted+=result["valid"].get<bool>();fallbacks+=result["fallback_used"].get<bool>();
    }
    require(count==6,"MISSING_QUERY");const Json summary={{"record","working_row_summary"},{"mode",work?"work":"full"},{"queries",count},{"accepted",accepted},{"fallbacks",fallbacks},{"all_valid",accepted==6},{"process_through_before_summary_s",seconds(process_started)},{"outer_wall_is_complete_cost",true},{"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false},{"adoptable",false}};
    std::cout<<summary.dump()<<'\n'<<std::flush;require(std::cout.good(),"OUTPUT_FAILURE");return accepted==6?0:1;
  }catch(const std::exception & e) {std::cout<<Json({{"record","working_row_rejection"},{"completed_queries",count},{"reason",e.what()},{"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false},{"adoptable",false}}).dump()<<'\n'<<std::flush;std::cerr<<e.what()<<'\n';return 2;}
}
#endif
}
#ifndef WORKING_ROW_TEST
int main(int argc,char ** argv) {return working_row::main_program(argc,argv);}
#else
namespace
{
using namespace working_row;
n::Result synthetic(std::vector<double> primal,std::vector<double> dual)
{n::Result r;r.valid=true;r.status=0;r.iterations=1;r.primal=std::move(primal);r.dual=std::move(dual);r.certified_bound=1.;return r;}
TEST(WorkingRow, NegativeRawDualIsNeverClipped)
{const n::Problem p{1,{1.},{1.}};const auto r=inspect(p,{1.},{0},synthetic({0.},{-1e-20}));
 EXPECT_FALSE(r["pass"]);
 EXPECT_EQ(r["reason"],"NEGATIVE_RAW_DUAL");
 EXPECT_EQ(r["mapped_dual"][0],-1e-20);
 EXPECT_TRUE(r["bound"].is_null());}
TEST(WorkingRow, NonfiniteAndStatusAreRejected)
{const n::Problem p{1,{1.},{1.}};auto raw=synthetic({0.},{INFINITY});
 EXPECT_EQ(inspect(p,{1.},{0},raw)["reason"],"SOLVER_NONFINITE");raw=synthetic({0.},{0.});raw.status=1;
 EXPECT_EQ(inspect(p,{1.},{0},raw)["reason"],"SOLVER_STATUS");raw=synthetic({NAN},{0.});
 EXPECT_FALSE(inspect(p,{1.},{0},raw)["pass"]);}
TEST(WorkingRow, FullRowsAndUnitboxAreAlwaysChecked)
{const n::Problem p{1,{1.,1.},{1.,.25}};
 EXPECT_EQ(inspect(p,{1.},{0},synthetic({.5},{1.}))["reason"],"FULL_ROW_VIOLATION");const n::Problem empty{1,{}, {}};
 EXPECT_EQ(inspect(empty,{1.},{},synthetic({1.1},{}))["reason"],"UNITBOX_VIOLATION");}
TEST(WorkingRow, OnlyOneFallbackAndNoOracleGate)
{const n::Problem p{1,{1.,1.},{1.,.25}};int calls=0;const auto result=solve_query(p,{1.},{0},true,[&](const n::Problem & selected,const auto &) {++calls;return selected.b.size()==1?synthetic({.5},{1.}):synthetic({.25},{0.,1.});});
 EXPECT_EQ(calls,2);
 EXPECT_TRUE(result["valid"]);
 EXPECT_TRUE(result["fallback_used"]);
 EXPECT_EQ(result["selected_attempt"],1);
 EXPECT_EQ(result["mapped_dual"],Json::array({0.,1.}));
 calls=0;const auto failure=solve_query(p,{1.},{0},true,[&](const auto &,const auto &) {++calls;auto r=synthetic({0.},{});r.status=2;return r;});
 EXPECT_EQ(calls,2);
 EXPECT_FALSE(failure["valid"]);
 EXPECT_EQ(failure["attempts"].size(),2u);
 calls=0;const auto loose=solve_query(p,{1.},{0},true,[&](const auto &,const auto &) {++calls;return synthetic({0.},{0.});});
 EXPECT_TRUE(loose["valid"]);
 EXPECT_EQ(calls,1);
 EXPECT_GE(loose["bound"].get<double>(),1.);}
TEST(WorkingRow, FullModeAndExceptionsDoNotRetry)
{const n::Problem p{1,{1.},{1.}};int calls=0;const auto r=solve_query(p,{1.},{0},false,[&](const auto &,const auto &)->n::Result {++calls;throw std::runtime_error("synthetic failure");});
 EXPECT_EQ(calls,1);
 EXPECT_FALSE(r["valid"]);
 EXPECT_EQ(r["attempts"][0]["runtime"]["reason"],"SOLVER_EXCEPTION");}
TEST(WorkingRow, StableRowsAreStrictAndBaseExcludesOldMeasurements)
{EXPECT_THROW(row_ids(Json::array({2,2}),4),std::invalid_argument);
 EXPECT_THROW(row_ids(Json::array({4}),4),std::invalid_argument);
 EXPECT_THROW(row_ids(Json::array({-1}),4),std::invalid_argument);
 EXPECT_THROW(row_ids(Json::array({1.5}),4),std::invalid_argument);
 EXPECT_THROW(row_ids(Json::array({4294967482ULL}),346),std::invalid_argument);
 EXPECT_THROW(integer(Json(2.5),1,7),std::invalid_argument);
 EXPECT_THROW(integer(Json(true),1,7),std::invalid_argument);
 EXPECT_THROW(integer(Json(4294967298ULL),1,7),std::invalid_argument);
 EXPECT_EQ(base_rows(7).size(),44u);
 EXPECT_EQ(base_rows(2).size(),6u);for(int i:base_rows(7)) {EXPECT_FALSE(i>=12 && i<198);}EXPECT_THROW(finite_json(Json(INFINITY)),std::invalid_argument);}
Json metadata()
{return {{"id",0},{"matrix",0},{"original_query_id",550},{"key",{0,0,0,0}},{"frame_id",193},{"rhs_revision",0},{"observed_clock",1009.65},{"query_time",1009.65},{"time",1009.65},{"origin",1009.65},{"current_time",1009.65},{"spec",{{"first",1000.},{"reference",1000.}}},{"curve",{{"kind","current_state_taylor"},{"reference",1009.65}}},{"context",{{"leaf",0},{"axis",0},{"derivative",0},{"sign",1},{"tau_index",1},{"tau",.16}}}};}
TEST(WorkingRow, FixedIdentityRejectsStaleVersionAndOrder)
{auto x=metadata();
 EXPECT_NO_THROW(identity(x,0));
 EXPECT_THROW(identity(x,1),std::invalid_argument);
 EXPECT_THROW(identity(x,6),std::invalid_argument);x["rhs_revision"]=1;
 EXPECT_THROW(identity(x,0),std::invalid_argument);x=metadata();x["query_time"]=1009.60;
 EXPECT_THROW(identity(x,0),std::invalid_argument);x=metadata();x["matrix"]=1;
 EXPECT_THROW(identity(x,0),std::invalid_argument);x=metadata();x["id"]=0.;
 EXPECT_THROW(identity(x,0),std::invalid_argument);x=metadata();x["key"][0]=false;
 EXPECT_THROW(identity(x,0),std::invalid_argument);x=metadata();x["rhs_revision"]=0.;
 EXPECT_THROW(identity(x,0),std::invalid_argument);}
}
#endif
