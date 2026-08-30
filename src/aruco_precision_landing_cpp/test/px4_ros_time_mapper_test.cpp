// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/px4_ros_time_mapper.hpp"
#include "aruco_precision_landing_cpp/vehicle_pose_history.hpp"

#include <array>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp
{
namespace
{

TEST(Px4RosTimeMapperTest, ReproducesFilteredReceiptToMappedSampleTime)
{
  Px4RosTimeMapper mapper({0.05, 0.10});

  const auto first = mapper.update(1'000'000U, 1'010'000U, 11.012);
  ASSERT_TRUE(first.has_value());
  EXPECT_NEAR(first->filtered_offset_s, 10.002, 1.0e-12);
  EXPECT_NEAR(first->sample_time_s, 11.002, 1.0e-12);
  EXPECT_FALSE(first->history_reset_required);

  const auto second = mapper.update(1'020'000U, 1'030'000U, 11.034);
  ASSERT_TRUE(second.has_value());
  const double expected_offset = 10.002 + 0.05 * (10.004 - 10.002);
  EXPECT_NEAR(second->filtered_offset_s, expected_offset, 1.0e-12);
  EXPECT_NEAR(second->sample_time_s, 1.020 + expected_offset, 1.0e-12);
  EXPECT_FALSE(second->history_reset_required);
}

TEST(Px4RosTimeMapperTest, RejectsDuplicateAndInvalidInputsWithoutProducingMapping)
{
  Px4RosTimeMapper mapper({0.05, 0.10});
  ASSERT_TRUE(mapper.update(1'000'000U, 1'000'000U, 11.0).has_value());

  EXPECT_FALSE(mapper.update(1'010'000U, 1'000'000U, 11.01).has_value());
  EXPECT_FALSE(mapper.update(0U, 1'020'000U, 11.02).has_value());
  EXPECT_FALSE(mapper.update(1'020'000U, 0U, 11.02).has_value());
  EXPECT_FALSE(mapper.update(
      1'020'000U, 1'020'000U,
      std::numeric_limits<double>::quiet_NaN()).has_value());
  EXPECT_FALSE(mapper.update(1'020'000U, 1'020'000U, 0.0).has_value());
}

TEST(Px4RosTimeMapperTest, BackwardTimeAndLargeOffsetJumpRequestHistoryReset)
{
  Px4RosTimeMapper mapper({0.05, 0.10});
  ASSERT_TRUE(mapper.update(1'000'000U, 1'000'000U, 11.0).has_value());

  const auto backward = mapper.update(900'000U, 900'000U, 10.9);
  ASSERT_TRUE(backward.has_value());
  EXPECT_TRUE(backward->history_reset_required);
  EXPECT_NEAR(backward->sample_time_s, 10.9, 1.0e-12);

  const auto large_jump = mapper.update(920'000U, 920'000U, 11.2);
  ASSERT_TRUE(large_jump.has_value());
  EXPECT_TRUE(large_jump->history_reset_required);
  EXPECT_NEAR(large_jump->sample_time_s, 11.2, 1.0e-12);
}

TEST(Px4RosTimeMapperTest, RestoredReplayStatePreservesOrderingAndResetSemantics)
{
  Px4RosTimeMapper production({0.05, 0.10});
  ASSERT_TRUE(production.update(1'000'000U, 1'000'000U, 11.000).has_value());
  ASSERT_TRUE(production.update(1'008'000U, 1'008'000U, 11.012).has_value());

  Px4RosTimeMapper replay({0.05, 0.10});
  replay.restore_state_for_replay(production.state());

  // 相同 receipt time 不是 rollback；只要 PX4 sync 前进，两边必须得到完全相同结果。
  const auto same_receipt_production = production.update(1'016'000U, 1'016'000U, 11.012);
  const auto same_receipt_replay = replay.update(1'016'000U, 1'016'000U, 11.012);
  ASSERT_TRUE(same_receipt_production.has_value());
  ASSERT_TRUE(same_receipt_replay.has_value());
  EXPECT_DOUBLE_EQ(
    same_receipt_production->filtered_offset_s, same_receipt_replay->filtered_offset_s);
  EXPECT_DOUBLE_EQ(
    same_receipt_production->sample_time_s, same_receipt_replay->sample_time_s);
  EXPECT_FALSE(same_receipt_production->history_reset_required);
  EXPECT_EQ(
    same_receipt_production->history_reset_required,
    same_receipt_replay->history_reset_required);

  EXPECT_FALSE(production.update(1'020'000U, 1'016'000U, 11.020).has_value());
  EXPECT_FALSE(replay.update(1'020'000U, 1'016'000U, 11.020).has_value());

  const auto rollback_production = production.update(900'000U, 900'000U, 10.900);
  const auto rollback_replay = replay.update(900'000U, 900'000U, 10.900);
  ASSERT_TRUE(rollback_production.has_value());
  ASSERT_TRUE(rollback_replay.has_value());
  EXPECT_TRUE(rollback_production->history_reset_required);
  EXPECT_EQ(
    rollback_production->history_reset_required, rollback_replay->history_reset_required);
  EXPECT_DOUBLE_EQ(rollback_production->filtered_offset_s, rollback_replay->filtered_offset_s);
  EXPECT_DOUBLE_EQ(rollback_production->sample_time_s, rollback_replay->sample_time_s);
}

TEST(Px4RosTimeMapperTest, RejectsInvalidReplayState)
{
  Px4RosTimeMapper mapper({0.05, 0.10});
  Px4RosTimeMapperState inconsistent;
  inconsistent.have_filtered_offset = true;
  EXPECT_THROW(mapper.restore_state_for_replay(inconsistent), std::invalid_argument);

  Px4RosTimeMapperState invalid;
  invalid.have_filtered_offset = true;
  invalid.have_last_observation = true;
  invalid.filtered_offset_s = 10.0;
  invalid.last_receipt_time_s = 11.0;
  EXPECT_THROW(mapper.restore_state_for_replay(invalid), std::invalid_argument);
}

TEST(Px4RosTimeMapperTest, SameTimingProvenanceProducesSamePoseHistory)
{
  Px4RosTimeMapper mapper_a({0.05, 0.10});
  Px4RosTimeMapper mapper_b({0.05, 0.10});
  VehiclePoseHistory history_a({2.0, 0.03});
  VehiclePoseHistory history_b({2.0, 0.03});
  const std::array<std::array<double, 3>, 3> provenance{{
    {{1'000'000.0, 1'010'000.0, 11.012}},
    {{1'020'000.0, 1'030'000.0, 11.034}},
    {{1'040'000.0, 1'050'000.0, 11.056}},
  }};

  for (std::size_t index = 0; index < provenance.size(); ++index) {
    const auto & event = provenance[index];
    const auto map_a = mapper_a.update(
      static_cast<std::uint64_t>(event[0]), static_cast<std::uint64_t>(event[1]), event[2]);
    const auto map_b = mapper_b.update(
      static_cast<std::uint64_t>(event[0]), static_cast<std::uint64_t>(event[1]), event[2]);
    ASSERT_TRUE(map_a.has_value());
    ASSERT_TRUE(map_b.has_value());
    EXPECT_DOUBLE_EQ(map_a->sample_time_s, map_b->sample_time_s);
    const VehicleKinematicState state{
      Pose3d{
        Eigen::Vector3d{static_cast<double>(index), 0.0, -1.0},
        Eigen::Quaterniond::Identity()},
      Eigen::Vector3d{static_cast<double>(index), 0.5, -0.25},
      true};
    ASSERT_EQ(
      history_a.add_sample(state, map_a->sample_time_s),
      history_b.add_sample(state, map_b->sample_time_s));
  }

  const double image_sample_time_s = 11.023;
  const auto state_a = history_a.lookup_state(image_sample_time_s);
  const auto state_b = history_b.lookup_state(image_sample_time_s);
  ASSERT_TRUE(state_a.has_value());
  ASSERT_TRUE(state_b.has_value());
  EXPECT_TRUE(state_a->pose.translation.isApprox(state_b->pose.translation, 0.0));
  EXPECT_TRUE(state_a->velocity_ned_mps.isApprox(state_b->velocity_ned_mps, 0.0));
  EXPECT_DOUBLE_EQ(state_a->pose.rotation.w(), state_b->pose.rotation.w());
}

TEST(Px4RosTimeMapperTest, RejectsInvalidParameters)
{
  EXPECT_THROW(Px4RosTimeMapper({0.0, 0.10}), std::invalid_argument);
  EXPECT_THROW(Px4RosTimeMapper({1.1, 0.10}), std::invalid_argument);
  EXPECT_THROW(Px4RosTimeMapper({0.05, 0.0}), std::invalid_argument);
  EXPECT_THROW(
    Px4RosTimeMapper({0.05, std::numeric_limits<double>::quiet_NaN()}),
    std::invalid_argument);
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
