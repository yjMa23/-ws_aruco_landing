// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "journal.hpp"
#include <iostream>
#include <stdexcept>
namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
/** @brief stdin/stdout无损日志转换，非法/截断退出1并保留已经输出的完整前缀。 */
int main(int argc,char ** argv)
{
  try {
    if(argc!=2) {throw std::invalid_argument("use --encode or --decode");}
    const std::string mode=argv[1];std::string line;
    if(mode=="--encode") {j::Writer writer(std::cout,true);while(std::getline(std::cin,line)) {writer.write(j::Json::parse(line));}}
    else if(mode=="--decode") {j::read_magic(std::cin);while(j::read_record(std::cin,line)) {std::cout<<line<<'\n';}}
    else {throw std::invalid_argument("unknown journal conversion mode");}
    if(std::cin.bad()) {throw std::runtime_error("journal input failure");}
    std::cout.flush();if(!std::cout) {throw std::runtime_error("journal output failure");}
  }catch(const std::exception & error) {std::cerr<<error.what()<<'\n';return 1;}
}
