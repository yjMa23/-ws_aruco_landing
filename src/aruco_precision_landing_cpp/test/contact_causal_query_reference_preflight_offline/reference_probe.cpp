// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "reference.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
namespace q=aruco_precision_landing_cpp::causal_query_reference_preflight_offline;
/** @brief 仅六轴端点标量数学核，不读取P/GT或调用LP，无预测源/控制资格。 */
int main(int argc,char ** argv)
{
  try {
    if(argc!=3||std::string(argv[1])!="--math-only") {throw std::runtime_error("math-only input required");}
    std::ifstream source(argv[2]);nlohmann::json input;source>>input;
    if(!input.is_array()||input.size()!=6) {throw std::runtime_error("six axes required");}
    nlohmann::json means=nlohmann::json::array();
    for(const auto & axis:input) {
      if(!axis.is_array()||axis.size()!=2||axis[0].size()!=2||axis[1].size()!=2) {throw std::runtime_error("two endpoint intervals required");}
      means.push_back(q::from_endpoints({q::I(axis[0][0],axis[0][1]),q::I(axis[1][0],axis[1][1])}));
    }
    std::cout<<nlohmann::json{{"mean_pva",means},{"scalar_reference_only",true},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}}.dump()<<'\n';return 0;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
