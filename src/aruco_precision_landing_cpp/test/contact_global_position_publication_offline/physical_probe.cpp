// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "publication.hpp"
#include <fstream>
#include <iostream>
namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
/** @brief ≤12叶的显式物理单元探针；拒绝原193完整输入，无LP/控制副作用。 */
int main(int argc,char ** argv)
{
  try {if(argc!=2) {throw std::invalid_argument("small synthetic input required");}std::ifstream file(argv[1]);g::Json input;file>>input;if(input.at("synthetic")!=true||input.at("leaves").size()>12) {throw std::invalid_argument("synthetic only");}
    std::vector<g::Leaf> leaves;for(const auto & v:input.at("leaves")) {g::Leaf l;l.id=v.at("id");l.axis=v.at("axis");l.revision=v.at("revision");l.upper=v.at("upper").get<decltype(l.upper)>();l.curvature=v.at("curvature");l.jerk=v.at("jerk");l.acceleration=g::I(v.at("acceleration")[0],v.at("acceleration")[1]);leaves.push_back(l);}
    std::cout<<g::envelope(leaves,input.at("mean").get<g::Mean>(),input.at("origin")).dump()<<'\n';return 0;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
