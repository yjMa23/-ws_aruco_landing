// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
namespace b=aruco_precision_landing_cpp::batch_interior_support_offline;
using J=nlohmann::json;
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
std::vector<double> values(const J & array)
{
  need(array.is_array(),"VECTOR_REQUIRED");std::vector<double> result;
  for(const auto & x:array) {need(x.is_number() && std::isfinite(x.get<double>()),"FINITE_NUMBER");result.push_back(x.get<double>());}return result;
}
/**
 * @brief 原单case相同批内点调用，失败时由生成副本输出快照，不形成任何新支持资格。
 * @param argc/argv 仅--case0；stdin为一条case0/20q及EOF，原时钟/spec由合同固定。
 * @return 0数值正常返回；1数值拒绝（诊断可已成功）；2输入/输出或同步异常。
 * @note std::exception写stderr，无source注册/GT/控制命令；原模块未修改。
 */
int main(int argc,char ** argv)
{
  try {
    need(argc==2 && std::string(argv[1])=="--case0","USE_CASE0");const auto started=b::Clock::now();
    std::string literal,extra;need(static_cast<bool>(std::getline(std::cin,literal)) && !std::getline(std::cin,extra),"SINGLE_CASE_EOF");
    const auto request=J::parse(literal);need(request.at("record")=="joint_case" && request.at("id")==0 && request.at("model_index")==0 &&
      request.at("frame_id")==193 && request.at("kind")=="state_193" && request.at("current_time")==1009.65 && request.at("origin")==1009.65 &&
      request.at("model_reference")==1000. && request.at("spec").at("first")==1000. && request.at("spec").at("reference")==1000.,"CASE0_IDENTITY");
    const auto & raw=request.at("problem");need(raw.at("columns")==2,"CASE0_DIMENSION");
    b::Problem p{2,values(raw.at("a")),values(raw.at("b"))};need(request.at("queries").size()==20,"QUERY_COVERAGE");
    std::vector<std::vector<double>> qs;for(int i=0;i<20;++i) {need(request.at("queries")[i].at("id")==i,"QUERY_ORDER");qs.push_back(values(request.at("queries")[i].at("q")));}
    need(request.at("rhs_revision").is_number_unsigned() || (request.at("rhs_revision").is_number_integer() && request.at("rhs_revision").get<std::int64_t>()>=0),"REVISION");
    const auto revision=request.at("rhs_revision").get<std::uint64_t>();auto coordinates=request.at("spec");coordinates.erase("amplitude");
    const auto deadline=started+std::chrono::milliseconds(50);b::Batch engine;engine.synchronize(p,revision,coordinates.dump(),deadline);
    const auto result=engine.solve(qs,false,revision,deadline);
    std::cout<<J({{"record","case0_diagnostic_result"},{"input_literal",literal},{"revision",revision},{"valid",result.valid},{"reason",result.reason},
      {"elapsed_s",result.elapsed_s},{"returned",result.supports.size()},{"adoptable",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n'<<std::flush;
    return std::cout.good()?(result.valid?0:1):2;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 2;}
}
