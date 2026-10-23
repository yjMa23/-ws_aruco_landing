// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "bernstein_support.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <iostream>
#include <stdexcept>
namespace b=aruco_precision_landing_cpp::bernstein_support_offline;
using Json=nlohmann::json;
using I=b::Interval;
I interval(const Json & value)
{
  if(!value.is_array() || value.size()!=2) {throw std::invalid_argument("interval pair required");}
  return I(value.at(0).get<double>(),value.at(1).get<double>());
}
std::vector<I> intervals(const Json & values)
{std::vector<I> result;for(const auto & value:values) {result.push_back(interval(value));}return result;}
Json pairs(const std::vector<I> & values)
{Json out=Json::array();for(I value:values) {out.push_back({value.lo,value.hi});}return out;}
/**
 * @brief 逐行导出支持/基变换/子区间核的原始输入及实际证书，不调用LP或GT。
 * @return 正常EOF为0，非法输入/算术/IO失败为1，stderr保留原因及已输出完整前缀。
 */
int main()
{
  try {
    std::string line;while(std::getline(std::cin,line)) {
      const Json input=Json::parse(line);const auto start=std::chrono::steady_clock::now();const std::string op=input.at("op");Json output;
      if(op=="support") {
        const auto & problem=input.at("problem");aruco_precision_landing_cpp::native_support_offline::Problem p;
        p.columns=problem.at("columns");p.a=problem.at("a").get<std::vector<double>>();p.b=problem.at("b").get<std::vector<double>>();
        b::Controls controls;for(const auto & row:input.at("controls")) {controls.push_back(intervals(row));}
        const auto result=b::support_controls(p,input.at("transform").get<std::vector<double>>(),controls,intervals(input.at("additive")));
        output=Json::array();for(const auto & value:result) {output.push_back({{"q_mid",value.q_mid},{"weights",value.weights},{"objective_pad",value.objective_pad},{"support_bound",value.support_bound},{"upper",value.upper},{"unitbox",value.unitbox}});}
      }else if(op=="power") {
        output=pairs(b::bernstein_controls(intervals(input.at("coefficients")),input.at("left"),input.at("right")));
      }else if(op=="range") {
        const I value=b::bernstein_range(intervals(input.at("controls")),interval(input.at("normalized")));output={value.lo,value.hi};
      }else {throw std::invalid_argument("unknown kernel operation");}
      const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
      std::cout<<Json{{"input",input},{"output",output},{"kernel_only_s",elapsed},{"not_source_or_control",true}}.dump()<<'\n';
      if(!std::cout) {throw std::runtime_error("kernel output failure");}
    }
    if(std::cin.bad()) {throw std::runtime_error("kernel input failure");}
    std::cout.flush();if(!std::cout) {throw std::runtime_error("kernel output failure");}
  }catch(const std::exception & error) {std::cerr<<error.what()<<'\n';return 1;}
}
