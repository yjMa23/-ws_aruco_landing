// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "witness.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
namespace q=aruco_precision_landing_cpp::square_root_joint_support_offline;
/**
 * @brief 从固定原P夹具实际生成严格见证及端点下界，供独立有理数核验。
 * @param argc/argv 唯一参数为夹具路径；系数无物理单位，不推进模型时间。
 * @return 成功输出输入身份和见证并返回0；输入、期限或见证失败返回1。
 * @note 保留原10秒期限和全部可行性门；不调用LP或修改输入文件。
 */
int main(int argc,char ** argv)
{
  try {
    if(argc!=2) {throw std::invalid_argument("fixture path required");}
    std::ifstream input(argv[1]);nlohmann::json f;input>>f;const auto & p=f.at("problem");
    const q::Problem problem{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};
    const auto raw=f.at("raw").get<std::vector<double>>(),center=f.at("center").get<std::vector<double>>(),direction=f.at("q").get<std::vector<double>>();
    const auto deadline=q::Clock::now()+std::chrono::seconds(10);q::WitnessBank bank(problem);
    if(!bank.offer(center,deadline)) {throw std::runtime_error("center rejected");}
    const auto w=bank.bound(direction,raw,deadline);if(!w.valid) {throw std::runtime_error("witness rejected");}
    q::Interval lower(f.at("constant_interval").at(0),f.at("constant_interval").at(1));
    for(int j=0;j<problem.columns;++j) {
      q::Interval point(w.point[j]);if(w.kind=="MIX") {point=(q::Interval(1.)-q::Interval(w.tau))*point+q::Interval(w.tau)*q::Interval(w.center[j]);}
      lower=lower+q::Interval(direction[j])*point;
    }
    const nlohmann::json out={{"problem",p},{"raw",f.at("raw")},{"center",f.at("center")},{"q",f.at("q")},{"lower",lower.lo},
      {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}};
    std::cout<<out.dump()<<'\n';return 0;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
