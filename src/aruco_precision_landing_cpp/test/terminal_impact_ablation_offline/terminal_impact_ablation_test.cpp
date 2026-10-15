// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "terminal_nmpc_full_duration.hpp"
#include <gtest/gtest.h>
#include <filesystem>
namespace aruco_precision_landing_cpp
{
/** @brief 复用原六场景/原full安全执行者，消融的inner结果与完整执行资格由独立参考分开验收。 */
TEST(TerminalImpactAblation, OriginalSixScenesActualStrictOuterExecution)
{
  for(int scene=0;scene<6;++scene){
    const auto config=TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(scene));
    ASSERT_FALSE(std::filesystem::exists(config.name));
    const auto result=TerminalNmpcFullDuration::run(config,config.name);
    EXPECT_LE(result.executed_duration_s,1.0);EXPECT_EQ(result.fixed_terminal_time_s,config.epoch_origin_s+1.0);
    if(scene==5){EXPECT_EQ(result.status,"INFEASIBLE_WITH_CERTIFICATE");EXPECT_EQ(result.backend_calls,0);EXPECT_TRUE(result.commands.empty());}
    if(!result.success){EXPECT_FALSE(result.failure_reason.empty());}
  }
}
}  // namespace aruco_precision_landing_cpp
