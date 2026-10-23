// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "process_noise_source.hpp"
using namespace aruco_precision_landing_cpp;
#include "export_support.hpp"

namespace sp = aruco_precision_landing_cpp::singer_process_noise_calibration_offline;
namespace st = aruco_precision_landing_cpp::singer_translation;
namespace pn = aruco_precision_landing_cpp::singer_process_noise_offline;

TEST(ProcessNoiseSelectedSource, DevelopmentEpisodesMatchFrozenSelectedFilter)
{
  const auto & data = source();
  int frames = 0;
  for (int scene = 0; scene < 5; ++scene) {
    st::Stream reference(data, scene, .25);
    pn::Filter selected_filter(.005);
    const auto & rows = data.episode(scene);
    ASSERT_EQ(rows.size(), 601u);
    const auto & first = rows.front();
    sp::source::Producer frozen(first.episode, first.seed, first.epoch);
    sp::Producer selected(first.episode, first.seed, first.epoch);
    for (const auto & raw : rows) {
      const auto base = reference.next(raw);
      selected_filter.observe(raw.observation.relative_position + raw.observation.original_body_position,
        base.baseline.update_status, raw.origin_time);
      sp::source::Input input;
      input.episode = raw.episode;
      input.seed = raw.seed;
      input.epoch = raw.epoch;
      input.sequence = raw.sequence;
      input.tick = raw.tick;
      input.origin = raw.origin_time;
      input.available = raw.observation.available;
      input.relative_pose.translation = raw.observation.relative_position;
      input.relative_pose.rotation = raw.observation.measured_orientation;
      input.image_body_position = raw.observation.original_body_position;
      const auto original = frozen.next(input);
      const auto actual = selected.next(input);
      const auto & expected = base.baseline;
      EXPECT_EQ(actual.status, expected.update_status);
      EXPECT_EQ(actual.valid, expected.raw_prediction_valid);
      EXPECT_EQ(actual.supported, expected.supported);
      EXPECT_EQ(actual.accepted_count, expected.accepted_since_initialization);
      EXPECT_EQ(actual.status, original.status);
      EXPECT_EQ(actual.valid, original.valid);
      EXPECT_EQ(actual.supported, original.supported);
      EXPECT_EQ(actual.accepted_count, original.accepted_count);
      if (expected.raw_prediction_valid) {
        ASSERT_EQ(actual.coarse.size(), base.candidate.size());
        ASSERT_EQ(original.coarse.size(), base.candidate.size());
        ASSERT_EQ(actual.coarse.size(), 21u);
        ASSERT_EQ(actual.dense.size(), 201u);
        for (std::size_t i = 0; i < actual.coarse.size(); ++i) {
          const auto selected = selected_filter.predict(raw.origin_time + actual.coarse[i].tau);
          for (int axis = 0; axis < 3; ++axis) {
            EXPECT_DOUBLE_EQ(actual.coarse[i].p[axis], selected(axis, 0));
            EXPECT_DOUBLE_EQ(actual.coarse[i].v[axis], selected(axis, 1));
            EXPECT_DOUBLE_EQ(actual.coarse[i].a[axis], selected(axis, 2));
          }
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.w(), base.candidate[i].q.w());
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.x(), base.candidate[i].q.x());
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.y(), base.candidate[i].q.y());
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.z(), base.candidate[i].q.z());
          for (int axis = 0; axis < 3; ++axis) {
            EXPECT_DOUBLE_EQ(actual.coarse[i].w[axis], base.candidate[i].w[axis]);
            EXPECT_DOUBLE_EQ(actual.coarse[i].alpha[axis], base.candidate[i].alpha[axis]);
          }
          EXPECT_EQ(observed_prediction_offline::difference(original.coarse[i], base.candidate[i]), 0.0);
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.w(), original.coarse[i].q.w());
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.x(), original.coarse[i].q.x());
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.y(), original.coarse[i].q.y());
          EXPECT_DOUBLE_EQ(actual.coarse[i].q.z(), original.coarse[i].q.z());
          for (int axis = 0; axis < 3; ++axis) {
            EXPECT_DOUBLE_EQ(actual.coarse[i].w[axis], original.coarse[i].w[axis]);
            EXPECT_DOUBLE_EQ(actual.coarse[i].alpha[axis], original.coarse[i].alpha[axis]);
          }
          EXPECT_EQ(observed_prediction_offline::difference(actual.dense[i * 10], actual.coarse[i]), 0.0);
        }
      } else {
        EXPECT_TRUE(actual.coarse.empty());
        EXPECT_TRUE(actual.dense.empty());
      }
      ++frames;
    }
  }
  EXPECT_EQ(frames, 3005);
}

TEST(ProcessNoiseSelectedSource, IdentityAndClockFailuresDoNotConsumeHistory)
{
  sp::source::Input first;
  first.episode = "selected-source-test";
  first.seed = 7;
  first.epoch = 1;
  first.sequence = 1;
  first.tick = 0;
  first.origin = 1000.;
  first.available = true;
  first.relative_pose.rotation = Eigen::Quaterniond::Identity();
  sp::Producer producer(first.episode, first.seed, first.epoch);
  sp::Producer control(first.episode, first.seed, first.epoch);
  const auto initial = producer.next(first);
  const auto control_initial = control.next(first);
  EXPECT_EQ(initial.status, control_initial.status);
  EXPECT_EQ(initial.accepted_count, control_initial.accepted_count);
  auto bad = first;
  bad.tick = 1;
  bad.sequence = 2;
  bad.origin = 1000.05;
  bad.epoch = 2;
  EXPECT_THROW(producer.next(bad), std::runtime_error);
  bad.epoch = 1;
  const auto after_rejection = producer.next(bad);
  const auto control_after = control.next(bad);
  EXPECT_EQ(after_rejection.status, control_after.status);
  EXPECT_EQ(after_rejection.valid, control_after.valid);
  EXPECT_EQ(after_rejection.supported, control_after.supported);
  EXPECT_EQ(after_rejection.accepted_count, control_after.accepted_count);
  ASSERT_EQ(after_rejection.coarse.size(), control_after.coarse.size());
  for (std::size_t i = 0; i < after_rejection.coarse.size(); ++i) {
    EXPECT_EQ(observed_prediction_offline::difference(after_rejection.coarse[i], control_after.coarse[i]), 0.0);
  }
  EXPECT_THROW(producer.next(bad), std::runtime_error);
}
