// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "rows.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace
{
using Json=nlohmann::json;
namespace e=aruco_precision_landing_cpp::equivalent_rows_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
using I=aruco_precision_landing_cpp::joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
constexpr const char * kInput="6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12";
constexpr const char * kIdentity="d655a469377220d1be6176a26c4fa0d8ef57e1542197369386c01203da82f895";
constexpr const char * kSchema="contact_equivalent_rows_v1";
void require(bool value,const char * reason) {if(!value) {throw std::runtime_error(reason);}}
double elapsed(Clock::time_point start)
{return std::chrono::duration<double>(Clock::now()-start).count();}

class Hash
{
public:
  Hash():context_(EVP_MD_CTX_new(),EVP_MD_CTX_free)
  {require(context_ && EVP_DigestInit_ex(context_.get(),EVP_sha256(),nullptr)==1,"SHA_INIT");}
  void add(const void * data,std::size_t length)
  {require(EVP_DigestUpdate(context_.get(),data,length)==1,"SHA_UPDATE");}
  std::string finish()
  {
    std::array<unsigned char,EVP_MAX_MD_SIZE> digest{};unsigned size=0;
    require(EVP_DigestFinal_ex(context_.get(),digest.data(),&size)==1,"SHA_FINAL");
    std::ostringstream out;for(unsigned i=0;i<size;++i) {out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(digest[i]);}
    return out.str();
  }
private:
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> context_;
};
std::string sha(const std::string & value)
{Hash hash;hash.add(value.data(),value.size());return hash.finish();}
std::string matrix_sha(const n::Problem & p)
{
  Hash hash;hash.add(p.a.data(),p.a.size()*sizeof(double));hash.add(p.b.data(),p.b.size()*sizeof(double));return hash.finish();
}
Json pair(I x) {return Json::array({x.lo,x.hi});}
Json scope(Json value)
{
  value["proof_schema"]=kSchema;value["H_s"]=0;value["adoptable"]=false;
  value["source_gate_pass"]=false;value["full_offline_goal_pass"]=false;return value;
}
void emit(const Json & value)
{std::cout<<value.dump()<<'\n'<<std::flush;require(static_cast<bool>(std::cout),"OUTPUT_FAILURE");}

struct Stats
{
  std::uint64_t cases{0},original_rows{0},retained_rows{0},queries{0},phases{0},work{0},retained_work{0};
  double construction_s{0.};
  void add(std::size_t full,std::size_t kept,std::size_t q,bool phase,double duration)
  {
    ++cases;original_rows+=full;retained_rows+=kept;queries+=q;phases+=phase;
    work+=full*(q+phase);retained_work+=kept*(q+phase);construction_s+=duration;
  }
  Json json() const
  {return {{"cases",cases},{"original_rows",original_rows},{"retained_rows",retained_rows},{"queries",queries},
    {"phases",phases},{"work",work},{"retained_work",retained_work},{"construction_s",construction_s}};}
};
const std::map<std::string,int> kCounts{{"bootstrap_base",544},{"bootstrap_refined",544},
  {"precontract_100",272},{"precontract_193",272},{"state_100",275},{"state_193",275}};

/**
 * @brief 消费已资格完整电池，一次固定构图；完整输入与原case SHA逐项绑定。
 * @param identity 原独立历史身份报告，不消费其任何支持点或GT。
 * @return 输出2182图、全部侧账和固定门摘要，仅工程门全过返回true；异常保留前缀。
 * @throws 文件/身份/协议/数值或I/O错误；不注册源或产生控制命令。
 */
bool battery(const std::string & identity_path)
{
  const auto started=Clock::now();
  std::ifstream file(identity_path,std::ios::binary);require(static_cast<bool>(file),"IDENTITY_FILE");
  std::ostringstream buffer;buffer<<file.rdbuf();require(!file.bad(),"IDENTITY_READ");
  const std::string identity_literal=buffer.str();require(sha(identity_literal)==kIdentity,"IDENTITY_SHA");
  const Json identity=Json::parse(identity_literal);
  require(identity.at("pass_identity")==true && identity.at("query_direction_identity_pass")==true &&
    identity.at("inputs_unchanged")==true && identity.at("battery_sha256")==kInput &&
    identity.at("case_sha256").size()==2182,"IDENTITY_QUALIFICATION");
  Hash input_hash;std::map<std::string,Stats> kinds,families;std::map<int,Stats> frames;
  std::size_t count=0,queries=0,phases=0;bool ended=false;std::string line;
  while(std::getline(std::cin,line)) {
    require(!std::cin.eof(),"UNTERMINATED_INPUT");require(!ended,"TRAILING_INPUT");
    const auto case_started=Clock::now();input_hash.add(line.data(),line.size());input_hash.add("\n",1);
    const auto parsed=Clock::now();const Json input=Json::parse(line);const double parse_s=elapsed(parsed);
    const auto validating=Clock::now();
    if(input.at("record")=="battery_preparation_summary") {
      require(count==2182 && input.at("cases")==count && input.at("queries")==15340 &&
        input.at("phase_cases")==1088 && input.at("kinds")==Json(kCounts),"INPUT_SUMMARY");
      ended=true;continue;
    }
    require(count<2182 && input.at("record")=="joint_case" && input.at("id")==count,"CASE_ORDER");
    const auto literal_sha=sha(line);require(literal_sha==identity.at("case_sha256").at(count),"CASE_LITERAL_SHA");
    n::Problem p;p.columns=input.at("problem").at("columns");
    p.a=input.at("problem").at("a").get<std::vector<double>>();p.b=input.at("problem").at("b").get<std::vector<double>>();
    require(matrix_sha(p)==input.at("matrix_sha256") && input.at("row_count")==p.b.size(),"FULL_MATRIX_IDENTITY");
    const std::string kind=input.at("kind");const int frame=input.at("frame_id");
    require(kCounts.count(kind) && (frame==100 || frame==193),"CASE_KIND_OR_FRAME");
    const bool phase=kind=="bootstrap_base" || kind=="bootstrap_refined";
    const std::size_t nq=input.at("queries").size();const double scale=input.at("spec").at("scale").at(0);
    const double validation_s=elapsed(validating);
    const auto result=e::build(p,scale);
    const auto encoding=Clock::now();Json selected=Json::array(),attempts=Json::array();
    for(const auto & value:result.pairs) {selected.push_back({{"positive",value.positive},{"negative",value.negative},{"key",value.key}});}
    for(const auto & value:result.attempts) {
      Json residual=Json::array();for(const auto & r:value.residual) {residual.push_back(pair(r));}
      attempts.push_back({{"sign",value.sign},{"j",value.j},{"i",value.i},{"k",value.k},
        {"theta",value.weights_valid?Json(value.theta):Json(nullptr)},
        {"beta",value.weights_valid?Json(value.beta):Json(nullptr)},
        {"weights_valid",value.weights_valid},{"residual",residual},{"defect",pair(value.defect)},
        {"upper",value.has_bound?pair(value.upper):Json(nullptr)},{"has_bound",value.has_bound},
        {"accepted",value.accepted},{"reason",value.reason},{"pop_order",value.pop_order}});
    }
    Json record={{"record","equivalent_row_result"},{"id",count},{"case_sha256",literal_sha},
      {"matrix_sha256",input.at("matrix_sha256")},{"pairs",selected},{"attempts",attempts},
      {"retained",result.retained},{"construction_s",result.construction_s},{"parse_s",parse_s},
      {"validation_s",validation_s},{"original_rows",p.b.size()},{"query_count",nq},{"phase",phase}};
    for(const auto * name:{"key","kind","frame_id","rhs_revision","samples","origin","current_time","model_reference"}) {record[name]=input.at(name);}
    emit(scope(std::move(record)));const double encode_flush_s=elapsed(encoding);
    emit(scope({{"record","equivalent_row_case_timing"},{"id",count},
      {"through_result_flush_s",elapsed(case_started)},{"encoding_through_result_flush_s",encode_flush_s}}));
    kinds[kind].add(p.b.size(),result.retained.size(),nq,phase,result.construction_s);
    frames[frame].add(p.b.size(),result.retained.size(),nq,phase,result.construction_s);
    if(phase) {families["phase"].add(p.b.size(),result.retained.size(),0,true,0.);}
    for(const auto & query:input.at("queries")) {
      const std::string family=query.at("context").at("kind");
      require(family=="coefficient" || family=="current" || family=="future","QUERY_FAMILY");
      families[family].add(p.b.size(),result.retained.size(),1,false,0.);
    }
    ++count;queries+=nq;phases+=phase;
  }
  require(!std::cin.bad() && ended && count==2182 && queries==15340 && phases==1088,"INCOMPLETE_INPUT");
  require(input_hash.finish()==kInput,"COMPLETE_INPUT_SHA");
  bool kind_gate=true,work_gate=true,time_gate=true;Json kind_json=Json::object(),frame_json=Json::object(),family_json=Json::object();
  for(const auto & expected:kCounts) {
    const auto & value=kinds.at(expected.first);require(value.cases==static_cast<std::uint64_t>(expected.second),"KIND_COVERAGE");
    kind_gate=kind_gate && 2*value.retained_rows<=value.original_rows;kind_json[expected.first]=value.json();
  }
  for(const int frame:{100,193}) {
    const auto & value=frames.at(frame);work_gate=work_gate && 5*value.retained_work<=value.work;
    time_gate=time_gate && value.construction_s<=(frame==100?.020:.010);frame_json[std::to_string(frame)]=value.json();
  }
  for(const auto & value:families) {family_json[value.first]=value.second.json();}
  emit(scope({{"record","equivalent_row_summary"},{"cases",count},{"queries",queries},{"phase_cases",phases},
    {"input_sha256",kInput},{"identity_sha256",kIdentity},{"kinds",kind_json},{"frames",frame_json},{"families",family_json},
    {"per_kind_work_gate",kind_gate},{"per_frame_work_gate",work_gate},{"construction_gate",time_gate},
    {"prefilter_pass",kind_gate && work_gate && time_gate},{"process_through_before_summary_s",elapsed(started)},
    {"LP_calls",0},{"QR_calls",0},{"NNLS_calls",0},{"GT_read",false}}));
  return kind_gate && work_gate && time_gate;
}
}

int main(int argc,char ** argv)
{
  try {
    static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559,"binary64 required");
    const std::uint64_t one=1;unsigned char first=0;std::memcpy(&first,&one,1);require(first==1,"LITTLE_ENDIAN_REQUIRED");
    if(argc==2 && std::string(argv[1])=="--self-test") {
      require(sha("abc")=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad","SHA_SELF_TEST");
      emit(scope({{"record","equivalent_row_self_test"},{"pass",true}}));return 0;
    }
    require(argc==3 && std::string(argv[1])=="--battery","usage: row_probe --battery IDENTITY_JSON < ORIGINAL_BATTERY");
    return battery(argv[2])?0:1;
  }catch(const std::exception & error) {
    std::cerr<<scope({{"record","equivalent_row_error"},{"reason",error.what()}}).dump()<<'\n';return 1;
  }
}
