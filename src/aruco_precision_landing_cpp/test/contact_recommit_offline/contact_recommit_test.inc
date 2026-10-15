// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// Included in the existing common runner namespace; the execution owner and plant stay unique.
/** @brief 生成与原共同任务逐字节相同的600源包，复用原30s预算而不改实际执行状态。 */
std::vector<ContactWindowInput> recommit_source(int scene)
{
  TerminalNominalState initial;initial.position_com_ned_m={.04,-.025,-5.};
  std::vector<ContactWindowInput> source;source.reserve(600);
  for (int k=0;k<600;++k) {
    auto in=window_test::input(static_cast<TerminalOfflineScenarioId>(scene),initial,
      {14.715,Eigen::Vector3d::Zero()},k,1);
    const std::string file="common_scene_"+std::to_string(scene)+"_tick_"+std::to_string(k)+".json";
    if (!std::filesystem::exists(file)) {common_source_file(scene,k,in);}
    source.push_back(std::move(in));
  }
  return source;
}
class CommonContactRecommitScenes : public ::testing::TestWithParam<int> {};
TEST_P(CommonContactRecommitScenes, ActualTwoFixedCaptureTimesAndContinuousRecoveries)
{const auto source=recommit_source(GetParam());common_mission(GetParam(),3,source,1);}
INSTANTIATE_TEST_SUITE_P(OriginalFive,CommonContactRecommitScenes,::testing::Values(0,1,2,3,4));
TEST(CommonContactRecommit, NoSecondTrustedEndpointKeepsOriginalWaitBudget)
{const auto source=recommit_source(0);common_mission(0,3,source,2);}
TEST(CommonContactRecommit, MissingNewPositionFeedbackStopsAtAuthorizedGap)
{const auto source=recommit_source(0);common_mission(0,3,source,3);}
TEST(CommonContactRecommit, LostAcknowledgementUsesOriginalRecoveryTimeout)
{const auto source=recommit_source(0);common_mission(0,3,source,4);}
TEST(CommonContactRecommit, ManualAbortAfterActualAckAdoptsNoNewTerminal)
{const auto source=recommit_source(0);common_mission(0,3,source,5);}
TEST(CommonContactSearchBudget, DefaultsPreserveOriginalFullEnumeration)
{ContactWindowInput in;EXPECT_EQ(in.maximum_opportunity_attempts,0U);EXPECT_EQ(in.opportunity_search_offset,0U);}
TEST(CommonContactSearchBudget, InvalidBudgetOrOffsetFailsWithoutAttempt)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  for (bool offset:{false,true}) {
    window_test::Harness h;auto in=window_test::input(TerminalOfflineScenarioId::kStatic,c.initial_state,c.initial_previous_control,0,h.task.generation());
    in.maximum_opportunity_attempts=offset?2:21;in.opportunity_search_offset=offset?20:0;
    const auto out=h.tick(in);EXPECT_EQ(out.state,ContactWindowState::RECOVER);EXPECT_TRUE(out.attempts.empty());EXPECT_FALSE(out.command);
  }
}
TEST(CommonContactSearchBudget, RotatedSingleAttemptRetainsAllTwentyEndpoints)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);window_test::Harness h;
  auto in=window_test::input(TerminalOfflineScenarioId::kStatic,c.initial_state,c.initial_previous_control,0,h.task.generation());
  in.terminal_times_s.clear();for(int j=1;j<=20;++j){in.terminal_times_s.push_back(1000+.05*j);}
  in.prefer_longest_horizon=true;in.maximum_opportunity_attempts=1;in.opportunity_search_offset=3;in.forecast.use_fixed_step_nominal=true;
  const auto offered=in.terminal_times_s;const auto out=h.tick(in);
  ASSERT_EQ(out.attempts.size(),1U);EXPECT_DOUBLE_EQ(out.attempts.front().terminal_time_s,1000.85);EXPECT_EQ(in.terminal_times_s,offered);
}
