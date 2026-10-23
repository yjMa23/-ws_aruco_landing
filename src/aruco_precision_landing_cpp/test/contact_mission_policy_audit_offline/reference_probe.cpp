// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "aruco_precision_landing_cpp/relative_descent_controller.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace aruco_precision_landing_cpp;

/**
 * @brief 只读原下降参数和实际参考初值，输出连续理想许可下的原内核序列。
 * @param argv cases CSV与不存在的输出CSV；每行含身份、初时、初高和10个原参数。
 * @return 完整有限重放为0，非法/已有输出/未到.5m为1。
 * @note 不读GT、不执行plant、不修改控制器/原数据；输出只作策略时间审计。
 */
int main(int argc, char ** argv)
{
  try {
    if (argc != 3 || std::filesystem::exists(argv[2])) {throw std::runtime_error("new output and cases required");}
    std::ifstream input(argv[1]); std::ofstream out(argv[2]);
    if (!input || !out) {throw std::runtime_error("audit input/output unavailable");}
    out.exceptions(std::ios::badbit | std::ios::failbit); out << std::setprecision(17);
    out << "case,step,elapsed_s,reference,phase,reached\n";
    std::string line; std::getline(input,line); int cases=0;
    while (std::getline(input,line)) {
      if (!line.empty() && line.back()=='\r') {line.pop_back();}
      std::stringstream stream(line); std::string field, name; std::getline(stream,name,',');
      std::vector<double> values;
      while (std::getline(stream,field,',')) {
        std::size_t used=0; const double value=std::stod(field,&used);
        if (used!=field.size() || !std::isfinite(value)) {throw std::runtime_error("invalid case value");}
        values.push_back(value);
      }
      if (values.size()!=12) {throw std::runtime_error("invalid case columns");}
      RelativeDescentParameters p; p.minimum_test_height_m=values[2];
      p.fast_height_threshold_m=values[3]; p.slow_height_threshold_m=values[4];
      p.fast_rate_mps=values[5]; p.medium_rate_mps=values[6]; p.slow_rate_mps=values[7];
      p.recovery_height_m=values[8]; p.recovery_rate_mps=values[9]; p.max_reference_tracking_error_m=values[10];
      const double dt=values[11]; if (dt!=.05) {throw std::runtime_error("original 50ms step required");}
      RelativeDescentController controller(p); double height=values[1]; bool reached=false;
      for (int step=0; step<=600; ++step) {
        const auto result=controller.update({height,true,true,false,dt});
        if (!result) {throw std::runtime_error("original descent rejected input");}
        height=result->height_reference_m; reached=result->reached_test_height;
        out << name << ',' << step << ',' << step*dt << ',' << height << ',' << int(result->phase) << ',' << reached << '\n';
        if (reached) {break;}
      }
      if (!reached) {throw std::runtime_error("ideal reference exceeded original 30s budget");}
      ++cases;
    }
    if (!cases) {throw std::runtime_error("no audit cases");}
    std::cout << "cases=" << cases << "; no plant or controller command executed\n";
    return 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}
