// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "newton.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
namespace b=aruco_precision_landing_cpp::square_root_joint_support_offline;
using J=nlohmann::json;
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
b::Matrix matrix(const J & r,int rows,int columns)
{
  need(r.at("rows")==rows && r.at("columns")==columns && r.at("values").is_array() &&
    r.at("values").size()==static_cast<std::size_t>(rows*columns),"MATRIX_SHAPE");
  b::Matrix out(rows,columns);for(int i=0;i<rows;++i) {for(int j=0;j<columns;++j) {
    const auto & x=r.at("values")[i*columns+j];need(x.is_number() && std::isfinite(x.get<double>()),"FINITE_NUMBER");out(i,j)=x.get<double>();
  }}return out;
}
J vector(const b::Vector & x) {return std::vector<double>(x.data(),x.data()+x.size());}
}
/**
 * @brief 只求记录快照的一次affine线性Newton步，不执行LP迭代或授控制资格。
 * @param argc/argv 仅--recorded-affine；stdin一条G/s/w/rp/rd矩阵JSON及EOF。
 * @return 0完整输出；2输入、期限、数值或输出失败。异常写stderr。
 * @note r_c按原binary64 s*w构造；读入、分解、计算和实际输出均含在一秒期限。
 */
int main(int argc,char ** argv)
{
  try {
    need(argc==2 && std::string(argv[1])=="--recorded-affine","MODE");const auto started=b::Clock::now();
    const auto deadline=started+std::chrono::seconds(1);std::string literal,extra;
    need(static_cast<bool>(std::getline(std::cin,literal)) && !std::getline(std::cin,extra),"SINGLE_LINE_EOF");
    const auto r=J::parse(literal);need(r.at("record")=="recorded_affine_input","RECORD");
    const int m=r.at("G").at("rows").get<int>(),n=r.at("G").at("columns").get<int>();
    need(m>=n && m<=2064 && n>0 && n<=8,"RESOURCE");const auto g=matrix(r.at("G"),m,n);
    const b::Vector s=matrix(r.at("s"),m,1),w=matrix(r.at("w"),m,1),rp=matrix(r.at("rp"),m,1),rd=matrix(r.at("rd"),n,1);
    const b::Vector rc=s.array()*w.array();b::NewtonFactor factor(g,s,w,deadline);const auto step=factor.solve(rp,rd,rc,deadline);
    std::cout<<J({{"record","recorded_affine_result"},{"input_literal",literal},{"rc",vector(rc)},
      {"dx",vector(step.x)},{"ds",vector(step.s)},{"dw",vector(step.w)},
      {"adoptable",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n'<<std::flush;
    need(b::Clock::now()<deadline && std::cout.good(),"OUTPUT_OR_DEADLINE");return 0;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 2;}
}
