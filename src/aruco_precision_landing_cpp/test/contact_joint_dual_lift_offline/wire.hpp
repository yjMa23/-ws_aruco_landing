// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <nlohmann/json.hpp>
#include <cstdint>
#include <iostream>
#include <stdexcept>
namespace aruco_precision_landing_cpp::joint_dual_lift_offline
{
/**
 * @brief 完整JSON值编码成长度帧CBOR并实际flush；不省略失败/证明字段。
 * @param record 原完整值，浮点保持其精确binary64值及类型。
 * @throws runtime_error 超16MiB或输出失败；无控制副作用。
 */
inline void emit(const nlohmann::json & record)
{
  const auto body=nlohmann::json::to_cbor(record);if(body.size()>16*1024*1024) {throw std::runtime_error("RECORD_TOO_LARGE");}
  char prefix[8];for(int i=0;i<8;++i) {prefix[i]=static_cast<char>((static_cast<std::uint64_t>(body.size())>>(8*i))&255);}
  std::cout.write(prefix,8);std::cout.write(reinterpret_cast<const char *>(body.data()),body.size());std::cout.flush();
  if(!std::cout.good()) {throw std::runtime_error("OUTPUT_FAILURE");}
}
}
