// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transport.hpp"
#include <iostream>
/** @brief 仅转换已执行日志，完整保留时钟/失败；非法/截断退出1，不调用Axis或LP。 */
int main(int argc,char ** argv)
{
  namespace j=aruco_precision_landing_cpp::owned_journal_offline;namespace p=aruco_precision_landing_cpp::prediction_journal_offline;
  try {
    if(argc!=2) {throw std::invalid_argument("--encode or --decode required");}const std::string mode=argv[1];std::string line;
    if(mode=="--encode") {p::Writer writer(std::cout,true);while(std::getline(std::cin,line)) {writer.write(j::pack(j::Json::parse(line)));}}
    else if(mode=="--decode") {p::read_magic(std::cin);while(p::read_record(std::cin,line)) {std::cout<<j::unpack(j::Json::parse(line)).dump()<<'\n';}}
    else {throw std::invalid_argument("unknown conversion mode");}
    if(std::cin.bad()) {throw std::runtime_error("input failure");}std::cout.flush();if(!std::cout.good()) {throw std::runtime_error("output failure");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
