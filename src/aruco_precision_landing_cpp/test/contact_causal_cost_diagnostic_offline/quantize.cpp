// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cost.hpp"
#include <iostream>
#include <string>
/** @brief 单元辅助：stdin十六进制binary64位型，输出整数ns与valid；无源/LP/控制。 */
int main()
{
  std::string line;while(std::getline(std::cin,line)) {const auto bits=std::stoull(line,nullptr,16);double value;std::memcpy(&value,&bits,sizeof(value));aruco_precision_landing_cpp::causal_cost_diagnostic::reset();const auto ns=aruco_precision_landing_cpp::causal_cost_diagnostic::nanoseconds(value);std::cout<<ns<<' '<<!aruco_precision_landing_cpp::causal_cost_diagnostic::state.invalid<<'\n';}
}
