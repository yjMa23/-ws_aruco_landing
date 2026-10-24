// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_prediction_journal_offline/journal.hpp"
#include <fstream>
#include <iostream>
/**
 * @brief 只读原CPJ记录并无损重编码权重，供逐位往返核验，不求支持/窗口或控制命令。
 * @param argv 一个保留CPJ路径；原种类/内容/异常前缀保持，输出为新日志表示。
 * @return 全流完成0，读取/格式/IO失败1，失败前缀保留；不生成任何源资格。
 */
int main(int argc,char ** argv)
{
  namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
  try {if(argc!=2) {throw std::invalid_argument("one retained journal required");}std::ifstream input(argv[1],std::ios::binary);j::read_magic(input);j::Writer writer(std::cout,true,true);std::string text;while(j::read_record(input,text)) {writer.write(j::Json::parse(text));}std::cout.flush();return std::cout?0:1;}
  catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
