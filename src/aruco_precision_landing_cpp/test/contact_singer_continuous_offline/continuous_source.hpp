// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "calibration_bounds.hpp"
#include "source_identity.hpp"

namespace aruco_precision_landing_cpp::singer_continuous
{
namespace op = observed_prediction_offline;
namespace ss = singer_source;

/**
 * @brief 把认证Singer完整21锚和固定联合球转成201点离线连续源，不读取GT。
 * @param input synthetic age0、NED、canonical exact-odom身份及原valid/support。
 * @param coarse 原Producer完整21均值，单位m/s/rad；坏suffix一律H0。
 * @return 全cell运动合同成立时H1；否则H0/无dense但保留全部20端点和原因。
 * @note 新合同仅离线；无执行、控制、runtime资格，不调用旧CA build。
 */
inline op::Packet build(const op::Origin & input, const std::vector<op::Mean> & coarse)
{
  op::Packet out; out.origin = input;
  const auto reject = [&](const std::string & why) {
      out.accepted = false; out.trusted_horizon = 0.; out.dense.clear(); out.reason = why;
      for (int j = 0; j < 20; ++j) {
        out.endpoints[j] = {double(j + 1) * .05, kBounds[j + 1].p, why};
      }
      return out;
    };
  if (input.artifact_sha != kArtifact || input.qualification_sha != kQualification) {
    return reject("UNKNOWN_SINGER_ARTIFACT_OR_QUALIFICATION");
  }
  if (input.epoch == 0 || input.sequence == 0 || input.clock != "SYNTHETIC" ||
    input.frame != "LOCAL_NED" || input.domain != "CANONICAL_SIMULATION_EXACT_ODOMETRY" ||
    input.tail_or_ood)
  {return reject("OOD_OR_FRAME_CLOCK_IDENTITY");}
  if (!std::isfinite(input.origin_time) || input.origin_time <= 0. ||
    !std::isfinite(input.observation_time) || !std::isfinite(input.publish_time) ||
    !std::isfinite(input.receive_time) || input.observation_time > input.origin_time ||
    input.origin_time != input.publish_time || input.publish_time != input.receive_time)
  {return reject("INVALID_TIME");}
  if (!input.valid) {return reject("INVALID_PREDICTION");}
  if (input.observation_time != input.origin_time) {return reject("STALE_OBSERVATION");}
  if (!input.supported) {return reject("UNSUPPORTED_ORIGIN");}
  try {
    ss::validate(coarse);
    for (int j = 0; j <= 20; ++j) {
      const auto & m = coarse[j]; const auto & b = kBounds[j];
      if (m.v.norm() + b.v > 2. || m.a.norm() > 5. || m.alpha.norm() > 1. ||
        m.w.norm() + b.w + 2. * std::sin(.5 * b.r) * m.w.norm() > 3.)
      {return reject("MEAN_OR_BALL_OUTSIDE_WHOLE_MOTION");}
    }
    // Singer的v沿左a的固定直线单调推进，w为线性；两者范数最大值在端点。
    for (int j = 0; j < 20; ++j) {
      const auto & m = coarse[j]; const auto next = ss::flow(m, .05);
      const auto & right = coarse[j + 1];
      const double V = std::max(m.v.norm(), next.v.norm());
      const double W = std::max(m.w.norm(), next.w.norm());
      const double rv = std::max(kBounds[j].v, kBounds[j + 1].v +
        (next.v - right.v).norm()) + (5. + m.a.norm()) * .025 + 2e-12;
      const double rw = std::max(kBounds[j].w, kBounds[j + 1].w +
        (next.w - right.w).norm()) + (1. + m.alpha.norm()) * .025 + 2e-12;
      const double rr = std::max(kBounds[j].r, kBounds[j + 1].r +
        op::rotation_distance(next.q, right.q)) + (3. + W) * .025 + 2e-12;
      if (V + rv > 2. || rr > 3.14159265358979323846 ||
        W + rw + 2. * std::sin(.5 * rr) * W > 3.)
      {return reject("CONTINUOUS_BALL_OUTSIDE_WHOLE_MOTION");}
    }
    out.dense.reserve(201);
    for (int k = 0; k <= 200; ++k) {
      const int j = k / 10, sub = k % 10;
      op::Point point;
      if (sub == 0) {point = {coarse[j], kBounds[j]};}
      else {
        point = {ss::flow(coarse[j], sub * .005), ss::conditional_bounds(
          coarse[j], coarse[j + 1], kBounds[j], kBounds[j + 1], sub * .005)};
        point.mean.tau = k * .005;
      }
      if (!op::finite(point.mean) || !op::finite(point.error)) {
        return reject("INVALID_DENSE_SUFFIX");
      }
      out.dense.push_back(point);
    }
  } catch (const std::exception & error) {return reject(std::string("INVALID_SINGER_SUFFIX:") + error.what());}
  out.accepted = true; out.trusted_horizon = 1.; out.reason = "ACCEPTED_OFFLINE_SINGER_CONTINUOUS";
  for (int j = 0; j < 20; ++j) {
    out.endpoints[j] = {double(j + 1) * .05, kBounds[j + 1].p,
      "ROBUST_GAP_NECESSARY_SET_EMPTY"};
  }
  return out;
}
}  // namespace aruco_precision_landing_cpp::singer_continuous
