// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cohort.hpp"
#include <fstream>
#include <iostream>
using namespace aruco_precision_landing_cpp;
/** @brief 已完整接收六轴后，以相同物理时间/旧参考计算三套完整200cell；无控制资格。 */
int main(int argc,char ** argv)
{
  try {if(argc!=2) {throw std::invalid_argument("one comparison input required");}
    std::ifstream in(argv[1]);nlohmann::json data;in>>data;const auto start=std::chrono::steady_clock::now();
    const double origin=data.at("origin");const native_continuous_offline::Envelope e;const auto & ref=data.at("reference");const auto & axes=data.at("axes");
    auto old=persistent_forest_offline::continuous_snapshot(ref,origin,e,true);
    auto own=persistent_forest_offline::continuous_snapshot(axes,origin,e,true);
    auto held=persistent_forest_offline::continuous_snapshot(axes,origin,e,true,ref);
    for(auto * p:{&old,&own,&held}) {(*p)["runs"]=current_cohort_offline::runs(*p);}
    std::cout<<nlohmann::json{{"old",old},{"own",own},{"held",held},{"H_s",0},{"source_gate_pass",false},{"comparison_before_encoding_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()}}.dump()<<'\n';return 0;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
