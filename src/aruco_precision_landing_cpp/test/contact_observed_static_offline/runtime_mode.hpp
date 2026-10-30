// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdlib>
#include <string_view>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/** @brief 仅显式diagnostic模式允许暂停物理时钟/忽略计算deadline；未知或缺失模式保持原拒绝。 */
inline bool diagnostic_mode()
{
  const char * mode=std::getenv("CONTACT_OBSERVED_STATIC_MODE");
  return mode && std::string_view(mode)=="diagnostic";
}
}
