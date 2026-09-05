// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_detector/visual_relative_twist.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <vector>

namespace aruco_detector
{
namespace
{

std::vector<VisualFlowTrack> tracks_for(
  const cv::Vec3d & origin, const cv::Vec3d & linear, const cv::Vec3d & angular,
  double dt, double scale = 1.0)
{
  std::vector<VisualFlowTrack> tracks;
  for (double x : {-0.9, -0.4, 0.4, 0.9}) {
    for (double y : {-0.7, 0.7}) {
      const cv::Vec3d p = origin + cv::Vec3d(x * scale, y * scale, 0.0);
      const cv::Vec3d derivative = linear + angular.cross(p - origin);
      const cv::Vec2d current(p[0] / p[2], p[1] / p[2]);
      const cv::Vec2d flow(
        (derivative[0] - current[0] * derivative[2]) / p[2],
        (derivative[1] - current[1] * derivative[2]) / p[2]);
      tracks.push_back({p, current - dt * flow, current});
    }
  }
  return tracks;
}

TEST(VisualRelativeTwist, RecoversTranslationRotationAndMixedMotion)
{
  const cv::Vec3d origin(0.3, -0.2, 5.0);
  for (const auto & linear : {cv::Vec3d(0, 0, 0), cv::Vec3d(0.2, -0.1, 0.04)}) {
    for (const auto & angular : {cv::Vec3d(0, 0, 0), cv::Vec3d(0.03, -0.02, 0.01)}) {
      for (double dt : {0.020 - 5e-13, 0.020, 0.033, 0.050, 0.050 + 5e-13}) {
        const auto result = estimate_visual_relative_twist(
          tracks_for(origin, linear, angular, dt), origin, dt);
        ASSERT_TRUE(result);
        EXPECT_LT(cv::norm(result->linear_camera_mps - linear), 1e-10);
        EXPECT_LT(cv::norm(result->angular_camera_radps - angular), 1e-10);
        EXPECT_EQ(result->rank, 6);
        EXPECT_LE(result->scaled_condition, 1e3);
      }
    }
  }
}

TEST(VisualRelativeTwist, RecoversGyroCompensatedTwistAndBodyLeverArm)
{
  const cv::Vec3d origin(0.3, -0.2, 5.0), u(0.2, -0.1, 0.04);
  const cv::Vec3d omega_deck(0.03, -0.02, 0.01), omega_camera(0.1, 0.02, -0.03);
  const auto result = estimate_visual_relative_twist(
    tracks_for(origin, u - omega_camera.cross(origin), omega_deck - omega_camera, 0.033),
    origin, 0.033);
  ASSERT_TRUE(result);
  EXPECT_LT(cv::norm(result->linear_camera_mps + omega_camera.cross(origin) - u), 1e-10);
  EXPECT_LT(cv::norm(result->angular_camera_radps + omega_camera - omega_deck), 1e-10);
  const cv::Matx33d rotation_body_camera(0, -1, 0, 1, 0, 0, 0, 0, 1);
  const cv::Vec3d omega_body = rotation_body_camera * omega_camera;
  const cv::Vec3d lever(0, 0, 0.14), body_velocity(2, -1, 0.2);
  const cv::Vec3d relative = rotation_body_camera *
    (result->linear_camera_mps + omega_camera.cross(origin)) + omega_body.cross(lever);
  const cv::Vec3d absolute = body_velocity + omega_body.cross(lever) + rotation_body_camera * u;
  EXPECT_LT(cv::norm(relative - (absolute - body_velocity)), 1e-10);
}

TEST(VisualRelativeTwist, RejectsInvalidInputAndDegenerateGeometry)
{
  const cv::Vec3d origin(0.3, -0.2, 5.0), zero(0, 0, 0);
  const auto valid = tracks_for(origin, zero, zero, 0.033);
  for (double dt : {0.0, 0.019, 0.051, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_FALSE(estimate_visual_relative_twist(valid, origin, dt));
  }
  auto short_tracks = valid;
  short_tracks.pop_back();
  EXPECT_FALSE(estimate_visual_relative_twist(short_tracks, origin, 0.033));
  EXPECT_FALSE(estimate_visual_relative_twist(std::vector<VisualFlowTrack>(8, valid[0]), origin, 0.033));
  EXPECT_FALSE(estimate_visual_relative_twist(tracks_for(origin, zero, zero, 0.033, 1e-5), origin, 0.033));
  for (double bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    for (int axis = 0; axis < 3; ++axis) {
      auto tracks = valid;
      tracks[0].point_camera_m[axis] = bad;
      EXPECT_FALSE(estimate_visual_relative_twist(tracks, origin, 0.033));
      auto bad_origin = origin;
      bad_origin[axis] = bad;
      EXPECT_FALSE(estimate_visual_relative_twist(valid, bad_origin, 0.033));
    }
    for (int axis = 0; axis < 2; ++axis) {
      auto tracks = valid;
      tracks[0].previous_normalized[axis] = bad;
      EXPECT_FALSE(estimate_visual_relative_twist(tracks, origin, 0.033));
      tracks = valid;
      tracks[0].current_normalized[axis] = bad;
      EXPECT_FALSE(estimate_visual_relative_twist(tracks, origin, 0.033));
    }
  }
  for (double depth : {-1.0, 0.0, 1e-6}) {
    auto tracks = valid;
    tracks[0].point_camera_m[2] = depth;
    EXPECT_FALSE(estimate_visual_relative_twist(tracks, origin, 0.033));
  }
}

}  // namespace
}  // namespace aruco_detector
