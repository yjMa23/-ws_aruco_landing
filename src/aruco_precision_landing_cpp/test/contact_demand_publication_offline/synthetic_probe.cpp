// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transaction.hpp"
#include <fstream>
#include <iostream>
namespace d=aruco_precision_landing_cpp::demand_publication_offline;
/** @brief 仅限≤12模型的显式合成单元输入；输出原证明/200cell，不执行固定193或授源资格。 */
int main(int argc,char ** argv)
{
  try {
    if(argc!=2) {throw std::invalid_argument("synthetic path required");}std::ifstream file(argv[1]);d::Json input;file>>input;if(input.at("synthetic")!=true) {throw std::invalid_argument("synthetic only");}
    if(input.at("mode")=="envelope") {std::vector<d::Leaf> leaves;for(const auto & j:input.at("leaves")) {d::Leaf l;l.id=j.at("id");l.axis=j.at("axis");l.revision=j.at("revision");l.upper=j.at("upper").get<decltype(l.upper)>();l.curvature=j.at("curvature").get<std::array<double,3>>();l.jerk=j.at("jerk");leaves.push_back(l);}if(leaves.size()>12) {throw std::invalid_argument("small synthetic only");}
      std::cout<<d::envelope(leaves,input.at("mean").get<d::Mean>(),input.at("origin").get<double>()).dump()<<'\n';return 0;}
    std::size_t total=0;for(const auto & axis:input.at("source").at("axes")) {total+=axis.at("models").size();}if(input.at("mode")!="owner"||total>12) {throw std::invalid_argument("small synthetic owner only");}
    const auto core=d::p::d::Clock::now();const auto r=d::transact(input.at("source"),input.at("assignment"),core,core+std::chrono::seconds(1));std::cout.write(r.journal.data(),r.journal.size());return r.complete?0:1;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
